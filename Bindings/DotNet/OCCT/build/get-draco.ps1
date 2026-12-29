<#
.SYNOPSIS
    Fetches and builds Google Draco, which OCCT needs for KHR_draco_mesh_compression.

.DESCRIPTION
    OCCT already implements Draco in RWGltf_CafWriter -- SetCompressionParameters exists
    and compiles unconditionally, because it is inline in the header. What is conditional
    is the implementation: every use of it in RWGltf_CafWriter.cxx sits behind
    #ifdef HAVE_DRACO, which OCCT defines only when configured with -DUSE_DRACO=ON.

    Built without it, RWGltf_CafWriter::Perform returns false and reports
    "cannot use Draco compression, Draco library missing." So it fails cleanly rather
    than writing an uncompressed file -- but it fails, which is why the library has to be
    here before the OCCT build rather than discovered afterwards.

    USE_DRACO defaults to OFF in OCCT's own CMakeLists, so this was never a missing
    feature; it was a flag nobody turned on.

    Draco is a static library. It ends up linked into TKDEGLTF and therefore into the
    shim's payload, which is the size trade being accepted here: roughly 1-2 MB of binary
    against ~95% off a geometry-dominated GLB. On a 500 MB six-module set that is
    ~25 MB out the other side.

.PARAMETER Version
    Draco release tag. 1.5.7 is the last release compatible with OCCT 8.0's usage.
#>
[CmdletBinding()]
param(
    [string]$Version = '1.5.7',
    [ValidateSet('win-x64', 'win-x86', 'win-arm64')]
    [string]$Rid = 'win-x64',
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

$dotnetRoot = Split-Path -Parent $PSScriptRoot
# Downloads and third-party builds live in this package's git-ignored artifacts/.
$artifacts = Join-Path $dotnetRoot 'artifacts'
$downloads = Join-Path $artifacts 'downloads'
$source = Join-Path $artifacts "draco-src/$Version"
$build = Join-Path $artifacts "draco-build/$Rid"
$install = Join-Path $artifacts "draco/$Rid"

# Runs a native tool and fails only on a non-zero EXIT CODE.
#
# Same helper as build-native.ps1, and for the same reason: PowerShell 5.1 promotes any
# stderr write from a native command into a NativeCommandError, and CMake writes
# deprecation notices to stderr routinely.
function Invoke-Native {
    param(
        [Parameter(Mandatory)][string]$Exe,
        [string[]]$Arguments,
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

$platform = switch ($Rid) {
    'win-x64' { 'x64' }
    'win-x86' { 'Win32' }
    'win-arm64' { 'ARM64' }
}

# Validate by the ARTEFACT, not by a marker file. A half-finished build leaves the
# directory present and the library missing, and a marker would call that done.
$probe = Join-Path $install 'lib/draco.lib'

if (-not $Force -and (Test-Path $probe) -and (Test-Path (Join-Path $install 'include/draco/compression/encode.h'))) {
    Write-Host "==> Reusing Draco at $install" -ForegroundColor Green
    return $install
}

New-Item -ItemType Directory -Force -Path $downloads | Out-Null

$archive = Join-Path $downloads "draco-$Version.zip"

# A truncated download is a zip that exists and cannot be opened. Check the signature
# rather than the presence.
if (Test-Path $archive) {
    $ok = $false
    try {
        $bytes = [System.IO.File]::ReadAllBytes($archive)
        $ok = $bytes.Length -gt 500KB -and $bytes[0] -eq 0x50 -and $bytes[1] -eq 0x4B
    }
    catch {
        $ok = $false
    }

    if (-not $ok) {
        Write-Host "==> Discarding a truncated download" -ForegroundColor Yellow
        Remove-Item -LiteralPath $archive -Force
    }
}

if (-not (Test-Path $archive)) {
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    $url = "https://github.com/google/draco/archive/refs/tags/$Version.zip"

    Write-Host "==> Downloading Draco $Version (~10 MB)" -ForegroundColor Cyan
    Write-Host "    $url" -ForegroundColor DarkGray

    $previous = $ProgressPreference
    try {
        $ProgressPreference = 'SilentlyContinue'
        Invoke-WebRequest -Uri $url -OutFile $archive -UseBasicParsing -TimeoutSec 600
    }
    finally {
        $ProgressPreference = $previous
    }
}

if (-not (Test-Path (Join-Path $source 'CMakeLists.txt'))) {
    Write-Host "==> Extracting" -ForegroundColor Cyan
    New-Item -ItemType Directory -Force -Path $source | Out-Null

    $staging = Join-Path $downloads "draco-extract-$Version"
    if (Test-Path $staging) {
        # Files only, one level, never recursive. Deleting a computed path recursively is
        # the shape of command that destroyed a working tree once.
        Get-ChildItem -LiteralPath $staging -Recurse -File | Remove-Item -Force
    }

    New-Item -ItemType Directory -Force -Path $staging | Out-Null
    Expand-Archive -LiteralPath $archive -DestinationPath $staging -Force

    $inner = Get-ChildItem -LiteralPath $staging -Directory | Select-Object -First 1
    if (-not $inner) { throw "Draco archive had no top-level directory" }

    Copy-Item -Path (Join-Path $inner.FullName '*') -Destination $source -Recurse -Force
}

Write-Host "==> Configuring Draco ($platform)" -ForegroundColor Cyan

# Everything off but the encoder/decoder. Draco ships tests, tools, a JS target and
# transcoder support; none of them are linked by OCCT and each one is build time and
# binary we would carry for nothing.
Invoke-Native -Exe 'cmake' -What 'Draco configure' -Arguments @(
    '-S', $source
    '-B', $build
    '-A', $platform
    "-DCMAKE_INSTALL_PREFIX=$install"
    '-DBUILD_SHARED_LIBS=OFF'
    '-DDRACO_TESTS=OFF'
    '-DDRACO_JS_GLUE=OFF'
    '-DDRACO_TRANSCODER_SUPPORTED=OFF'
    '-DDRACO_ANIMATION_ENCODING=OFF'
    '-DDRACO_POINT_CLOUD_COMPRESSION=ON'
    '-DDRACO_MESH_COMPRESSION=ON'
)

Write-Host "==> Building Draco" -ForegroundColor Cyan
Invoke-Native -Exe 'cmake' -What 'Draco build' -Arguments @(
    '--build', $build, '--config', 'Release', '--target', 'install', '--parallel'
)

# Draco's install layout has varied across releases: some place the library as
# draco.lib, others as draco_static.lib, and the install may land it in lib/ or
# directly in the prefix. OCCT's find_library looks for the name "draco" under
# 3RDPARTY_DRACO_DIR, so normalise to lib/draco.lib rather than hoping.
$lib = Get-ChildItem -LiteralPath $install -Recurse -File -Filter '*.lib' -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match '^draco(_static)?\.lib$' } |
    Select-Object -First 1

if (-not $lib) {
    # Not installed under the prefix; take it from the build tree.
    $lib = Get-ChildItem -LiteralPath $build -Recurse -File -Filter '*.lib' -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match '^draco(_static)?\.lib$' } |
        Select-Object -First 1
}

if (-not $lib) {
    throw "Draco built but no draco library was produced; looked under $install and $build"
}

$libDir = Join-Path $install 'lib'
New-Item -ItemType Directory -Force -Path $libDir | Out-Null

$target = Join-Path $libDir 'draco.lib'
if ($lib.FullName -ne $target) {
    Copy-Item -LiteralPath $lib.FullName -Destination $target -Force
}

# Headers likewise: confirm the one OCCT includes is actually reachable.
$header = Join-Path $install 'include/draco/compression/encode.h'
if (-not (Test-Path $header)) {
    $found = Get-ChildItem -LiteralPath $source -Recurse -File -Filter 'encode.h' -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -match 'compression' } | Select-Object -First 1

    if (-not $found) { throw "Draco headers not found after build" }

    # Copy the source tree's headers, which is where Draco keeps them.
    $srcInclude = Join-Path $install 'include/draco'
    New-Item -ItemType Directory -Force -Path $srcInclude | Out-Null
    Copy-Item -Path (Join-Path $source 'src/draco/*') -Destination $srcInclude -Recurse -Force
}

Write-Host ""
Write-Host "==> Draco ready" -ForegroundColor Green
Write-Host "    library: $target" -ForegroundColor DarkGray
Write-Host "    headers: $(Join-Path $install 'include')" -ForegroundColor DarkGray

return $install
