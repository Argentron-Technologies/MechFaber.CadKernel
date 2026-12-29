<#
.SYNOPSIS
    Builds occt_shim for one Windows RID and stages it with its OCCT dependencies
    under artifacts/native/<rid>/.

.DESCRIPTION
    Two modes:

    -OcctDir <path>   Use an existing OCCT install. Fastest; point it at an
                      unpacked upstream release or your own install tree.
                      Upstream's release build links FFmpeg, OpenVR, FreeImage,
                      TBB and jemalloc, so you will also need -ThirdPartyDir.

    -BuildOcct        Configure and build OCCT from the enclosing source tree,
                      with Draw, Tcl/Tk and every optional dependency OFF. Slower,
                      but produces the minimal redistributable payload you
                      actually want in a NuGet -- and the only mode that carries
                      the BRepExtrema_OverlapTool export patch.

.PARAMETER ForceOcct
    Rebuild OCCT even if an install exists. REQUIRED after a patch change: adding
    Standard_EXPORT to a header alters TKTopAlgo's export table and nothing else
    will notice. Implies -BuildOcct.

.EXAMPLE
    ./build-native.ps1 -Rid win-x64 -BuildOcct

.EXAMPLE
    ./build-native.ps1 -Rid win-x64 -OcctDir D:\occt-prebuilt -ThirdPartyDir D:\3rdparty
#>
[CmdletBinding()]
param(
    [ValidateSet('win-x64', 'win-x86', 'win-arm64')]
    [string]$Rid = 'win-x64',

    [string]$OcctDir,

    [switch]$BuildOcct,

    [switch]$ForceOcct,

    # Skip re-staging OCCT's runtime libraries. They do not change when only the
    # shim changes, and copying ~50 DLLs is the slowest part of an inner loop.
    [switch]$ShimOnly,

    # Extracted 3rdparty-vc14-64 tree. Needed only with upstream's PREBUILT OCCT,
    # whose TKernel/TKService hard-import tbb12, jemalloc, freeimage, openvr_api and
    # four FFmpeg DLLs. A self-built OCCT needs none of it.
    [string]$ThirdPartyDir,

    [string]$VcpkgRoot = $env:VCPKG_ROOT,

    [ValidateSet('Release', 'Debug')]
    [string]$Configuration = 'Release'
)

$ErrorActionPreference = 'Stop'

# Runs a native executable and fails only on a non-zero EXIT CODE.
#
# PowerShell 5.1 turns any stderr write from a native command into a
# NativeCommandError, which 'Stop' then treats as terminating -- and CMake writes
# deprecation warnings to stderr routinely. Without this a harmless warning aborts
# the build.
function Invoke-Native {
    param(
        [Parameter(Mandatory)][string]$Exe,
        [Parameter(ValueFromRemainingArguments)][string[]]$Arguments,
        [string]$What = 'command'
    )

    $previous = $ErrorActionPreference
    try {
        $ErrorActionPreference = 'Continue'
        & $Exe @Arguments 2>&1 | ForEach-Object { Write-Host $_ }
    }
    finally {
        $ErrorActionPreference = $previous
    }

    if ($LASTEXITCODE -ne 0) {
        throw "$What failed (exit $LASTEXITCODE)"
    }
}

# -ForceOcct implies -BuildOcct. Asking to REBUILD the kernel without also asking to
# build it skipped the block entirely and then failed with "supply -OcctDir", which
# points at the wrong thing.
if ($ForceOcct) { $BuildOcct = $true }

# Use the CMake that ships with the installed Visual Studio, ahead of any on PATH.
# A standalone CMake older than the Visual Studio has no generator for it, falls back
# to NMake, and then refuses '-A x64' (seen: CMake 4.1 with only VS 2026 installed).
# This process and the get-*.ps1 scripts it runs only; the machine's PATH is untouched.
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
if (Test-Path $vswhere) {
    $vsPath = & $vswhere -latest -prerelease -products '*' -property installationPath
    $vsCMake = if ($vsPath) {
        Join-Path $vsPath 'Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin'
    }
    if ($vsCMake -and (Test-Path (Join-Path $vsCMake 'cmake.exe'))) {
        $env:PATH = "$vsCMake;$env:PATH"
        Write-Host "==> CMake from Visual Studio: $vsCMake" -ForegroundColor DarkGray
    }
}

$dotnetRoot = Split-Path -Parent $PSScriptRoot          # Bindings/DotNet/OCCT
# The kernel is the sibling submodule, third_party/OCCT: our fork's
# mechfaber/<version> branch (see its MECHFABER-PATCHES.md).
$occtRoot = Join-Path (Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $dotnetRoot))) 'third_party/OCCT'
$artifacts = Join-Path $dotnetRoot 'artifacts'          # git-ignored
$stage = Join-Path $artifacts "native/$Rid"

# The OCCT commit names the kernel's build and install trees. Reusing an install
# keyed only by RID meant a moved submodule could quietly ship the OLD kernel unless
# someone remembered -ForceOcct; keyed by commit, a new kernel always builds fresh
# and the old trees stay valid for their own commit. A dirty tree gets its own key
# and is always rebuilt.
$occtKey = 'unknown'
if (Test-Path (Join-Path $occtRoot '.git')) {
    $occtKey = (& git -C $occtRoot rev-parse --short=12 HEAD).Trim()
    if (& git -C $occtRoot status --porcelain --untracked-files=no) {
        $occtKey += '-dirty'
        $ForceOcct = $true
        $BuildOcct = $true
    }
}

$script:ExtraRuntimeDirs = @()

# RID -> CMake platform name for the Visual Studio generator.
$platform = switch ($Rid) {
    'win-x64' { 'x64' }
    'win-x86' { 'Win32' }
    'win-arm64' { 'ARM64' }
}

Write-Host "==> RID $Rid (platform $platform), $Configuration" -ForegroundColor Cyan

# ---------------------------------------------------------------- build OCCT

if ($BuildOcct) {
    $occtBuild = Join-Path $artifacts "occt-build/$Rid-$occtKey"
    $occtInstall = Join-Path $artifacts "occt-install/$Rid-$occtKey"

    # OCCT is built once per commit and reused: adding a shim export must not cost a
    # 10-minute kernel rebuild. Pass -ForceOcct after changing build flags.
    Write-Host "==> OCCT $occtKey from $occtRoot" -ForegroundColor Cyan
    $existing = @(
        Join-Path $occtInstall 'lib/cmake/opencascade/OpenCASCADEConfig.cmake'
        Join-Path $occtInstall 'cmake/OpenCASCADEConfig.cmake'
    ) | Where-Object { Test-Path $_ } | Select-Object -First 1

    if ($existing -and -not $ForceOcct) {
        Write-Host "==> Reusing existing OCCT install at $occtInstall" -ForegroundColor Green
        Write-Host "    (pass -ForceOcct to rebuild the kernel)" -ForegroundColor DarkGray
        $OcctDir = $occtInstall
    }
    else {
        if (-not (Test-Path (Join-Path $occtRoot 'CMakeLists.txt'))) {
            throw "No OCCT source at $occtRoot. Run: git submodule update --init third_party/OCCT (or use -OcctDir)."
        }

        # The patches the shim needs are commits on our OCCT branch now. The script
        # still runs: it finds them present and verifies them, and it would apply them
        # to a plain upstream tree. Losing the export patch is a link error, losing the
        # Draco one a crash, so this check stays in front of every kernel build.
        Write-Host "==> Verifying OCCT patches" -ForegroundColor Cyan

        # -Arguments passed EXPLICITLY as an array. Invoke-Native is an advanced
        # function (it has [Parameter()] attributes), so it inherits PowerShell's
        # common parameters -- and cmake's "-P" unambiguously abbreviates
        # -PipelineVariable, which swallowed it before it reached cmake.
        Invoke-Native -Exe cmake -What 'OCCT patching' -Arguments @(
            "-DOCCT_ROOT=$($occtRoot -replace '\\', '/')"
            '-P'
            (Join-Path $dotnetRoot 'patches/apply-occt-patches.cmake')
        )

        Write-Host "==> Building OCCT from $occtRoot" -ForegroundColor Cyan

        $occtArgs = @(
            '-S', $occtRoot
            '-B', $occtBuild
            '-A', $platform
            "-DCMAKE_INSTALL_PREFIX=$occtInstall"
            '-DBUILD_LIBRARY_TYPE=Shared'
            # Draw needs Tcl/Tk, which we neither want to build nor redistribute.
            '-DBUILD_MODULE_Draw=OFF'
            '-DUSE_TK=OFF'
            '-DUSE_FREETYPE=ON'
            '-DBUILD_DOC_OcctOverview=OFF'

            # Explicitly OFF even though these are the defaults. Upstream's own
            # release build turns them ON, and its TKernel/TKService then hard-import
            # tbb12, jemalloc, freeimage, openvr_api and four FFmpeg DLLs -- none of
            # which we want to redistribute, and FFmpeg's licence status is a
            # question we do not need to answer. Stating them here means a stale
            # CMake cache cannot quietly reintroduce that payload.
            '-DUSE_FREEIMAGE=OFF'
            '-DUSE_FFMPEG=OFF'
            '-DUSE_OPENVR=OFF'
            '-DUSE_TBB=OFF'
            '-DUSE_EIGEN=OFF'
            '-DUSE_VTK=OFF'
            # NATIVE, not JEMALLOC or TBB: those add a runtime DLL dependency.
            '-DUSE_MMGR_TYPE=NATIVE'
        )

        if ($VcpkgRoot) {
            $toolchain = Join-Path $VcpkgRoot 'scripts/buildsystems/vcpkg.cmake'
            $occtArgs += "-DCMAKE_TOOLCHAIN_FILE=$toolchain"
            $occtArgs += '-DBUILD_USE_VCPKG=ON'
        }
        else {
            # No vcpkg: build a minimal FreeType ourselves. It is NOT optional --
            # TKService requires CSF_FREETYPE, and TKDESTEP/TKDEGLTF reach it through
            # TKXCAF -> TKV3d/TKService, so the Visualization module cannot be
            # switched off. One ~2.4 MB tarball instead of vcpkg plus
            # zlib/bzip2/png/brotli.
            $freetype = & (Join-Path $PSScriptRoot 'get-freetype.ps1') `
                -Rid $Rid -Configuration $Configuration

            # Do NOT test $LASTEXITCODE here. It reflects only the most recent NATIVE
            # command, so after a PowerShell script that returned early without
            # running an exe it holds a stale value from something else entirely.
            # Validate the returned path instead; get-freetype.ps1 throws on real
            # failure.
            $freetypeDir = @($freetype | Where-Object { $_ -is [string] })[-1]

            if (-not $freetypeDir -or
                -not (Test-Path (Join-Path $freetypeDir 'include/freetype2/ft2build.h'))) {
                throw "FreeType provisioning failed: no usable install at '$freetypeDir'"
            }

            $ftLib = Get-ChildItem (Join-Path $freetypeDir 'lib') -Filter 'freetype*.lib' |
                Select-Object -First 1
            $ftDll = Get-ChildItem (Join-Path $freetypeDir 'bin') -Filter 'freetype*.dll' `
                -ErrorAction SilentlyContinue | Select-Object -First 1

            # OCCT's freetype.cmake wants these spelled out individually; it does not
            # use find_package unless BUILD_USE_VCPKG is on.
            $occtArgs += @(
                "-D3RDPARTY_FREETYPE_DIR=$freetypeDir"
                "-D3RDPARTY_FREETYPE_INCLUDE_DIR_ft2build=$freetypeDir/include/freetype2"
                "-D3RDPARTY_FREETYPE_INCLUDE_DIR_freetype2=$freetypeDir/include/freetype2"
                "-D3RDPARTY_FREETYPE_LIBRARY_DIR=$freetypeDir/lib"
                "-D3RDPARTY_FREETYPE_LIBRARY=$($ftLib.FullName)"
            )

            if ($ftDll) {
                $occtArgs += @(
                    "-D3RDPARTY_FREETYPE_DLL_DIR=$freetypeDir/bin"
                    "-D3RDPARTY_FREETYPE_DLL=$($ftDll.FullName)"
                )
                $script:ExtraRuntimeDirs += (Join-Path $freetypeDir 'bin')
            }
        }

        # RapidJSON is header-only and required for glTF. Without it TKDEGLTF still
        # builds and RWGltf_CafWriter::Perform still LINKS, but every glTF write
        # fails at runtime with "[HAVE_RAPIDJSON undefined]" -- a silent capability
        # loss, which is why it is provisioned before the kernel build rather than
        # discovered afterwards.
        $rapidjson = & (Join-Path $PSScriptRoot 'get-rapidjson.ps1')
        $rapidjsonDir = @($rapidjson | Where-Object { $_ -is [string] })[-1]

        if ($rapidjsonDir -and (Test-Path (Join-Path $rapidjsonDir 'include/rapidjson/document.h'))) {
            $occtArgs += @(
                '-DUSE_RAPIDJSON=ON'
                "-D3RDPARTY_RAPIDJSON_DIR=$rapidjsonDir"
                "-D3RDPARTY_RAPIDJSON_INCLUDE_DIR=$rapidjsonDir/include"
            )
        }
        else {
            Write-Host "==> WARNING: no RapidJSON; glTF export will fail at runtime" -ForegroundColor Yellow
        }

        # Draco, for KHR_draco_mesh_compression. Same class of thing as RapidJSON: OCCT
        # compiles RWGltf_CafWriter::SetCompressionParameters either way, because it is
        # inline, but every use of it in the .cxx is behind #ifdef HAVE_DRACO. Without
        # this, asking for compression makes Perform() fail with "Draco library missing"
        # -- clean, but a failure.
        #
        # Unlike FreeType this IS optional: without it the writer still produces valid
        # uncompressed glTF, which is what every build before now did. So a Draco failure
        # warns rather than throws, and the shim degrades to writing full-size files.
        #
        # It is a static library, so it costs binary size in the shim rather than another
        # redistributable DLL. Measured against ~95% off a geometry-dominated GLB, that
        # is the trade.
        $dracoDir = $null
        try {
            $draco = & (Join-Path $PSScriptRoot 'get-draco.ps1') -Rid $Rid
            $dracoDir = @($draco | Where-Object { $_ -is [string] })[-1]
        }
        catch {
            Write-Host "==> WARNING: Draco provisioning failed: $($_.Exception.Message)" `
                -ForegroundColor Yellow
            $dracoDir = $null
        }

        $dracoLib = if ($dracoDir) { Join-Path $dracoDir 'lib/draco.lib' } else { $null }

        if ($dracoLib -and (Test-Path $dracoLib) -and
            (Test-Path (Join-Path $dracoDir 'include/draco/compression/encode.h'))) {

            # draco.cmake also hunts for a DEBUG library under libd/ or debug/lib and
            # leaves the variable at NOTFOUND when it finds none. We build Release only,
            # so point it at the same archive rather than leaving a NOTFOUND in the cache.
            $occtArgs += @(
                '-DUSE_DRACO=ON'
                "-D3RDPARTY_DRACO_DIR=$dracoDir"
                "-D3RDPARTY_DRACO_INCLUDE_DIR=$dracoDir/include"
                "-D3RDPARTY_DRACO_LIBRARY=$dracoLib"
                "-D3RDPARTY_DRACO_LIBRARY_DIR=$dracoDir/lib"
                "-D3RDPARTY_DRACO_LIBRARY_DEBUG=$dracoLib"
                "-D3RDPARTY_DRACO_LIBRARY_DIR_DEBUG=$dracoDir/lib"
            )
        }
        else {
            Write-Host "==> WARNING: no Draco; glTF compression will be unavailable" `
                -ForegroundColor Yellow
            $occtArgs += '-DUSE_DRACO=OFF'
        }

        Invoke-Native -Exe cmake -What 'OCCT configure' -Arguments $occtArgs
        Invoke-Native -Exe cmake -What 'OCCT build' -Arguments @(
            '--build', $occtBuild, '--config', $Configuration, '--target', 'install', '--parallel'
        )

        $OcctDir = $occtInstall
    }
}

if (-not $OcctDir) {
    throw 'Supply -OcctDir <existing OCCT install> or pass -BuildOcct.'
}

# OCCT installs its package config in a few different places depending on how it was
# produced; probe rather than guessing.
$configCandidates = @(
    Join-Path $OcctDir 'lib/cmake/opencascade'
    Join-Path $OcctDir 'cmake'
    Join-Path $OcctDir 'lib/cmake/OpenCASCADE'
    $OcctDir
)

$occtConfigDir = $configCandidates |
    Where-Object { $_ -and (Test-Path (Join-Path $_ 'OpenCASCADEConfig.cmake')) } |
    Select-Object -First 1

if (-not $occtConfigDir) {
    throw "Could not find OpenCASCADEConfig.cmake under $OcctDir. Checked: $($configCandidates -join '; ')"
}

Write-Host "==> OCCT config: $occtConfigDir" -ForegroundColor Cyan

# ---------------------------------------------------------------- build shim

$shimBuild = Join-Path $artifacts "shim-build/$Rid"

Invoke-Native -Exe cmake -What 'shim configure' -Arguments @(
    '-S', $dotnetRoot
    '-B', $shimBuild
    '-A', $platform
    "-DOpenCASCADE_DIR=$occtConfigDir"
    "-DCMAKE_INSTALL_PREFIX=$stage"
)

Invoke-Native -Exe cmake -What 'shim build' -Arguments @(
    '--build', $shimBuild, '--config', $Configuration, '--target', 'install', '--parallel'
)

# ------------------------------------------------------- stage dependencies

if ($ShimOnly) {
    $count = (Get-ChildItem -Path $stage -Filter '*.dll' -ErrorAction SilentlyContinue).Count
    Write-Host ""
    Write-Host "==> Shim rebuilt; reused $count already-staged libraries in $stage" -ForegroundColor Green
    return
}

$occtBin = @(
    Join-Path $OcctDir "win64/vc14/bin"
    Join-Path $OcctDir "win32/vc14/bin"
    Join-Path $OcctDir 'bin'
) | Where-Object { Test-Path $_ } | Select-Object -First 1

if (-not $occtBin) {
    throw "Could not locate OCCT runtime DLLs under $OcctDir"
}

Write-Host "==> Staging OCCT runtime from $occtBin" -ForegroundColor Cyan

New-Item -ItemType Directory -Force -Path $stage | Out-Null

# Clear existing DLLs first. Staging on top of a previous run leaves libraries from a
# DIFFERENT OCCT build in the same directory -- switching from a prebuilt kernel to a
# self-built one left FFmpeg, FreeImage, OpenVR, TBB and jemalloc behind. Worse, a
# stale TK*.dll beside freshly built ones is an ABI mismatch that corrupts at run
# time rather than failing to load.
#
# Files only, non-recursive, and occt_shim.dll was just installed here by CMake so it
# is kept. No recursive delete anywhere in this script.
Get-ChildItem -Path $stage -Filter '*.dll' -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -ne 'occt_shim.dll' } |
    ForEach-Object { Remove-Item -LiteralPath $_.FullName -Force }

# Copy EVERY DLL. Do NOT filter on a trailing "d" to exclude debug builds: OCCT names
# real toolkits TKG2d and TKG3d, and that heuristic silently dropped both, producing
# a shim that loads and then fails with 0x8007007E naming nothing.
#
# The debug/release split needs no heuristic anyway -- OCCT separates the two by
# directory (win64/vc14/bin vs bind), so choosing the directory already decides it.
Get-ChildItem -Path $occtBin -Filter '*.dll' |
    ForEach-Object { Copy-Item $_.FullName -Destination $stage -Force }

# Upstream's opencascade-*.zip does not bundle FreeType -- 3rdparty is packaged
# separately -- but TKService.dll imports it, and the shim reaches TKService via
# TKXCAF -> TKV3d. Stage our locally built copy whenever one exists, whichever path
# produced the OCCT tree.
$localFreetype = Join-Path $artifacts "freetype/$Rid/bin"
if ((Test-Path $localFreetype) -and $script:ExtraRuntimeDirs -notcontains $localFreetype) {
    $script:ExtraRuntimeDirs += $localFreetype
}

foreach ($extra in @($script:ExtraRuntimeDirs)) {
    if ($extra -and (Test-Path $extra)) {
        Write-Host "==> Staging dependency runtime from $extra" -ForegroundColor Cyan
        Get-ChildItem -Path $extra -Filter '*.dll' |
            ForEach-Object { Copy-Item $_.FullName -Destination $stage -Force }
    }
}

# Verify the import closure actually resolves, and fill gaps from the 3rdparty tree if
# one was supplied. Without this the failure surfaces only at run time as 0x8007007E,
# which names nothing at all.
$searchRoots = @()
if ($ThirdPartyDir) { $searchRoots += $ThirdPartyDir }
if (Test-Path $localFreetype) { $searchRoots += $localFreetype }

$resolved = & (Join-Path $PSScriptRoot 'resolve-deps.ps1') -StageDir $stage -SearchRoots $searchRoots
if (@($resolved)[-1] -ne $true) {
    throw 'Unresolved native dependencies (see list above). Supply -ThirdPartyDir, or build OCCT yourself with -BuildOcct, which needs none of them.'
}

$staged = (Get-ChildItem -Path $stage -Filter '*.dll').Count
Write-Host ""
Write-Host "==> Staged $staged libraries in $stage" -ForegroundColor Green
Write-Host "    Verify with:" -ForegroundColor Gray
Write-Host "    dotnet run --project Bindings/DotNet/OCCT/samples/Smoke -p:OcctLocalNativeDir=$stage" -ForegroundColor Gray
