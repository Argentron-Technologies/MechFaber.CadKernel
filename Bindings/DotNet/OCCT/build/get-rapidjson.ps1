<#
.SYNOPSIS
    Fetches RapidJSON headers, which OCCT needs for glTF read/write.

.DESCRIPTION
    Without RapidJSON, OCCT still builds TKDEGLTF and RWGltf_CafWriter::Perform still
    LINKS -- but every glTF write fails at runtime with "[HAVE_RAPIDJSON undefined]".
    That is a silent capability loss rather than a build error, which is why this runs
    BEFORE the OCCT build rather than being discovered afterwards.

    Header-only: nothing is compiled, only extracted. ~1 MB.
#>
[CmdletBinding()]
param(
    [string]$Version = '1.1.0',
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

$dotnetRoot = Split-Path -Parent $PSScriptRoot
# Downloads and third-party builds live in this package's git-ignored artifacts/.
$artifacts = Join-Path $dotnetRoot 'artifacts'
$downloads = Join-Path $artifacts 'downloads'
$install = Join-Path $artifacts 'rapidjson'

function Test-GzipArchive {
    param([string]$Path)
    if (-not (Test-Path $Path)) { return $false }
    if ((Get-Item $Path).Length -lt 100KB) { return $false }
    $bytes = [System.IO.File]::ReadAllBytes($Path)[0..1]
    return ($bytes[0] -eq 0x1F -and $bytes[1] -eq 0x8B)
}

if (-not $Force -and (Test-Path (Join-Path $install 'include/rapidjson/document.h'))) {
    Write-Host "==> Reusing RapidJSON at $install" -ForegroundColor Green
    return $install
}

New-Item -ItemType Directory -Force -Path $downloads, $install | Out-Null

$archive = Join-Path $downloads "rapidjson-$Version.tar.gz"

if ((Test-Path $archive) -and -not (Test-GzipArchive $archive)) {
    Remove-Item -LiteralPath $archive -Force
}

if (-not (Test-Path $archive)) {
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    $url = "https://github.com/Tencent/rapidjson/archive/refs/tags/v$Version.tar.gz"

    Write-Host "==> Downloading RapidJSON $Version (~1 MB)" -ForegroundColor Cyan
    Write-Host "    $url" -ForegroundColor DarkGray

    $previous = $ProgressPreference
    try {
        $ProgressPreference = 'SilentlyContinue'
        Invoke-WebRequest -Uri $url -OutFile $archive -UseBasicParsing -TimeoutSec 120
    }
    finally {
        $ProgressPreference = $previous
    }

    if (-not (Test-GzipArchive $archive)) {
        Remove-Item -LiteralPath $archive -Force -ErrorAction SilentlyContinue
        throw 'RapidJSON download did not produce a gzip archive'
    }

    Write-Host "    got $([math]::Round((Get-Item $archive).Length / 1MB, 1)) MB" -ForegroundColor Green
}

$extract = Join-Path $artifacts 'rapidjson-src'
if (Test-Path $extract) { Remove-Item -LiteralPath $extract -Recurse -Force }
New-Item -ItemType Directory -Force -Path $extract | Out-Null

$previous = $ErrorActionPreference
try {
    # tar writes progress to stderr, which PowerShell 5.1 would otherwise promote to a
    # terminating error.
    $ErrorActionPreference = 'Continue'
    & tar.exe -xzf $archive -C $extract 2>&1 | Out-Null
}
finally {
    $ErrorActionPreference = $previous
}

$source = Get-ChildItem $extract -Directory |
    Where-Object { Test-Path (Join-Path $_.FullName 'include/rapidjson/document.h') } |
    Select-Object -First 1

if (-not $source) { throw "Extracted RapidJSON but found no include/rapidjson/document.h under $extract" }

# Header-only: copy just the include tree, discard tests, examples and docs.
$target = Join-Path $install 'include'
if (Test-Path $target) { Remove-Item -LiteralPath $target -Recurse -Force }
Copy-Item -Path (Join-Path $source.FullName 'include') -Destination $install -Recurse -Force

Remove-Item -LiteralPath $extract -Recurse -Force

$count = (Get-ChildItem (Join-Path $install 'include') -Recurse -ErrorAction SilentlyContinue |
    Where-Object { -not $_.PSIsContainer }).Count
Write-Host "==> RapidJSON ready at $install ($count headers)" -ForegroundColor Green

return $install
