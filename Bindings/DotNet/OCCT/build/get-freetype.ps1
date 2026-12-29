<#
.SYNOPSIS
    Downloads and builds a minimal FreeType for Windows, and reports the CMake
    variables OCCT needs to find it.

.DESCRIPTION
    FreeType is NOT optional for this shim. TKXCAF depends on TKV3d and TKService,
    TKDESTEP and TKDEGLTF depend on TKXCAF, and TKService's EXTERNLIB.cmake lists
    CSF_FREETYPE. So the Visualization module cannot be switched off and FreeType
    must be present. (The code is guarded by HAVE_FREETYPE, so USE_FREETYPE=OFF is
    in principle viable -- untested here, and it would drop this dependency.)

    This avoids vcpkg deliberately. vcpkg would pull zlib, bzip2, libpng and brotli
    plus its own bootstrap -- roughly 30 MB -- when OCCT needs none of it. Every
    optional FreeType dependency is disabled here, so the download is one ~2.4 MB
    source tarball and the build takes well under a minute.

    Built SHARED, because OCCT's freetype.cmake requires 3RDPARTY_FREETYPE_DLL when
    BUILD_SHARED_LIBS is on. The resulting freetype.dll ships alongside OCCT.
#>
[CmdletBinding()]
param(
    [ValidateSet('win-x64', 'win-x86', 'win-arm64')]
    [string]$Rid = 'win-x64',

    [string]$Version = '2.13.3',

    [switch]$Force,

    [ValidateSet('Release', 'Debug')]
    [string]$Configuration = 'Release'
)

$ErrorActionPreference = 'Stop'

# See build-native.ps1: PowerShell 5.1 promotes native stderr to a terminating error
# under 'Stop', and CMake writes deprecation warnings to stderr as a matter of course.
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

    if ($LASTEXITCODE -ne 0) { throw "$What failed (exit $LASTEXITCODE)" }
}

$dotnetRoot = Split-Path -Parent $PSScriptRoot
# Downloads and third-party builds live in this package's git-ignored artifacts/.
$artifacts = Join-Path $dotnetRoot 'artifacts'

$downloads = Join-Path $artifacts 'downloads'
$sourceRoot = Join-Path $artifacts 'freetype-src'
$source = Join-Path $sourceRoot "freetype-$Version"
$buildDir = Join-Path $artifacts "freetype-build/$Rid"
$install = Join-Path $artifacts "freetype/$Rid"

$platform = switch ($Rid) {
    'win-x64' { 'x64' }
    'win-x86' { 'Win32' }
    'win-arm64' { 'ARM64' }
}

if (-not $Force -and (Test-Path (Join-Path $install 'include/freetype2/ft2build.h'))) {
    Write-Host "==> Reusing FreeType at $install" -ForegroundColor Green
    return $install
}

# ------------------------------------------------------------------ download

New-Item -ItemType Directory -Force -Path $downloads, $sourceRoot | Out-Null

$archive = Join-Path $downloads "freetype-$Version.tar.gz"

# A download that "succeeds" with an HTML error page is the worst failure mode here:
# it only surfaces later as a confusing "Unrecognized archive format", and a cached
# copy of it poisons every subsequent run. Validate the gzip magic bytes.
function Test-GzipArchive {
    param([string]$Path)

    if (-not (Test-Path $Path)) { return $false }
    if ((Get-Item $Path).Length -lt 500KB) { return $false }

    $bytes = [System.IO.File]::ReadAllBytes($Path)[0..1]
    return ($bytes[0] -eq 0x1F -and $bytes[1] -eq 0x8B)
}

# Discard a bad cached archive rather than trusting its mere existence.
if ((Test-Path $archive) -and -not (Test-GzipArchive $archive)) {
    $bad = [math]::Round((Get-Item $archive).Length / 1KB, 0)
    Write-Host "==> Discarding invalid cached archive (${bad} KB, not gzip)" -ForegroundColor Yellow
    Remove-Item -LiteralPath $archive -Force
    if (Test-Path $sourceRoot) { Remove-Item -LiteralPath $sourceRoot -Recurse -Force }
    New-Item -ItemType Directory -Force -Path $sourceRoot | Out-Null
}

if (-not (Test-Path $archive)) {
    # PowerShell 5.1 negotiates TLS 1.0 by default, which every one of these hosts
    # now refuses. Without this the failure reads "Unable to connect to the remote
    # server", which looks like a network problem rather than a handshake one.
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

    # GitHub first: it serves the tarball directly. SourceForge answers 200 with an
    # HTML interstitial instead of the file, and Savannah frequently times out.
    $mirrors = @(
        "https://github.com/freetype/freetype/archive/refs/tags/VER-$($Version -replace '\.', '-').tar.gz"
        "https://downloads.sourceforge.net/project/freetype/freetype2/$Version/freetype-$Version.tar.gz?use_mirror=autoselect"
        "https://download.savannah.gnu.org/releases/freetype/freetype-$Version.tar.gz"
    )

    Write-Host "==> Downloading FreeType $Version (~2.4 MB)" -ForegroundColor Cyan

    $got = $false
    foreach ($url in $mirrors) {
        Write-Host "    trying $($url.Split('?')[0])" -ForegroundColor DarkGray
        try {
            # A progress bar makes Invoke-WebRequest dramatically slower.
            $previous = $ProgressPreference
            $ProgressPreference = 'SilentlyContinue'
            Invoke-WebRequest -Uri $url -OutFile $archive -UseBasicParsing -TimeoutSec 120

            if (Test-GzipArchive $archive) { $got = $true; break }

            $actual = [math]::Round((Get-Item $archive).Length / 1KB, 0)
            Write-Host "    rejected: ${actual} KB and not gzip (probably an HTML page)" -ForegroundColor Yellow
            Remove-Item -LiteralPath $archive -Force
        }
        catch {
            Write-Host "    failed: $($_.Exception.Message.Split([char]10)[0])" -ForegroundColor Yellow
            if (Test-Path $archive) { Remove-Item -LiteralPath $archive -Force }
        }
        finally {
            $ProgressPreference = $previous
        }
    }

    if (-not $got) {
        throw "Could not download FreeType from any mirror. Fetch freetype-$Version.tar.gz manually into $downloads and re-run."
    }

    Write-Host "    got $([math]::Round((Get-Item $archive).Length / 1MB, 1)) MB" -ForegroundColor Green
}
else {
    Write-Host "==> Using cached $archive" -ForegroundColor Green
}

if (-not (Test-Path (Join-Path $source 'CMakeLists.txt'))) {
    Write-Host "==> Extracting" -ForegroundColor Cyan
    Invoke-Native tar.exe -xzf $archive -C $sourceRoot -What 'extraction'

    # The GitHub tag archive unpacks to freetype-VER-2-13-3/, not freetype-2.13.3/,
    # so locate the directory rather than assuming its name.
    if (-not (Test-Path (Join-Path $source 'CMakeLists.txt'))) {
        $found = Get-ChildItem $sourceRoot -Directory |
            Where-Object { Test-Path (Join-Path $_.FullName 'CMakeLists.txt') } |
            Select-Object -First 1

        if (-not $found) { throw "Extracted FreeType but found no CMakeLists.txt under $sourceRoot" }

        $source = $found.FullName
        Write-Host "    source at $source" -ForegroundColor DarkGray
    }
}

# --------------------------------------------------------------------- build

Write-Host "==> Configuring FreeType ($platform)" -ForegroundColor Cyan

# Every optional dependency off. OCCT needs only FreeType's core rasteriser; zlib and
# friends would each be another download for no benefit.
Invoke-Native -Exe cmake -What 'FreeType configure' -Arguments @(
    '-S', $source
    '-B', $buildDir
    '-A', $platform
    "-DCMAKE_INSTALL_PREFIX=$install"
    '-DBUILD_SHARED_LIBS=ON'
    '-DFT_DISABLE_ZLIB=ON'
    '-DFT_DISABLE_BZIP2=ON'
    '-DFT_DISABLE_PNG=ON'
    '-DFT_DISABLE_HARFBUZZ=ON'
    '-DFT_DISABLE_BROTLI=ON'
)

Invoke-Native -Exe cmake -What 'FreeType build' -Arguments @(
    '--build', $buildDir, '--config', $Configuration, '--target', 'install', '--parallel'
)

# -------------------------------------------------------------------- report

$header = Join-Path $install 'include/freetype2/ft2build.h'
if (-not (Test-Path $header)) {
    throw "FreeType installed but ft2build.h is not where expected: $header"
}

$lib = Get-ChildItem (Join-Path $install 'lib') -Filter 'freetype*.lib' | Select-Object -First 1
$dll = Get-ChildItem (Join-Path $install 'bin') -Filter 'freetype*.dll' -ErrorAction SilentlyContinue |
    Select-Object -First 1

Write-Host ""
Write-Host "==> FreeType ready at $install" -ForegroundColor Green
Write-Host "    lib: $($lib.Name)" -ForegroundColor DarkGray
Write-Host "    dll: $(if ($dll) { $dll.Name } else { '<none -- check BUILD_SHARED_LIBS>' })" -ForegroundColor DarkGray

return $install
