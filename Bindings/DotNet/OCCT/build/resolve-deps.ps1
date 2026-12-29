<#
.SYNOPSIS
    Finds every unresolved native import of occt_shim.dll and satisfies it from the
    given search roots.

.DESCRIPTION
    Upstream's prebuilt OCCT is built against a 3rdparty stack that the
    opencascade-*.zip does not contain. Its TKernel hard-imports tbb12 and jemalloc;
    its TKService hard-imports freeimage, openvr_api and four FFmpeg DLLs. Loading the
    shim then fails with 0x8007007E, naming nothing.

    Rather than hardcoding that list -- which would break the moment upstream changes
    its build -- this walks the actual import closure with dumpbin, resolves what it
    can from the search roots, and iterates, because each copied DLL can introduce
    imports of its own.

    Anything still unresolved is reported by name together with what needs it, which
    is the diagnostic Windows itself refuses to give.

.PARAMETER Prune
    Delete anything in StageDir that occt_shim.dll does not transitively need.

    The safe way to shrink the payload: trimming at BUILD time by removing toolkits
    risks runtime surprises a link error would not catch, whereas pruning what is
    already linked cannot change behaviour on any path the linker knows about.

    CAVEAT: libraries loaded by NAME at run time are invisible to a static closure.
    For this shim that means nothing today -- no viewer driver (TKOpenGl) is ever
    created and the OCAF document is never saved, so no storage-driver plugin is
    resolved. If either changes, add the library to -AlwaysKeep.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$StageDir,
    [string[]]$SearchRoots = @(),
    [switch]$Prune,
    [string[]]$AlwaysKeep = @(),
    [switch]$Quiet
)

$ErrorActionPreference = 'Stop'

if (-not (Test-Path $StageDir)) { throw "StageDir not found: $StageDir" }

# --------------------------------------------------------------- find dumpbin

# Ask vswhere for every installed Visual Studio, newest first, rather than naming
# one: a list of '...\2022' paths found nothing on a machine with only VS 2026
# (installed under '...\18'). The fixed paths stay as a fallback without vswhere.
$vsRoots = @()
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
if (Test-Path $vswhere) {
    $vsRoots = @(& $vswhere -all -prerelease -products '*' -sort -property installationPath)
}
$vsRoots += 'C:\Program Files\Microsoft Visual Studio\2022',
            'C:\Program Files (x86)\Microsoft Visual Studio\2022'

$dumpbin = foreach ($root in $vsRoots) {
    if (-not $root -or -not (Test-Path $root)) { continue }
    $found = Get-ChildItem (Join-Path $root 'VC\Tools\MSVC') -Recurse -Filter 'dumpbin.exe' `
        -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -like '*Hostx64\x64*' } |
        Select-Object -First 1
    if ($found) { $found; break }
}

if (-not $dumpbin) { throw 'dumpbin.exe not found; a VC++ toolset is required' }

# ------------------------------------------------------------------ index roots

$index = @{}
foreach ($root in $SearchRoots) {
    if (-not $root -or -not (Test-Path $root)) {
        if (-not $Quiet) { Write-Host "    (search root missing, skipped: $root)" -ForegroundColor DarkGray }
        continue
    }

    Get-ChildItem $root -Recurse -Filter '*.dll' -ErrorAction SilentlyContinue | ForEach-Object {
        $key = $_.Name.ToLower()
        # First match wins. 3rdparty trees often carry both a 32- and 64-bit copy;
        # prefer paths that look 64-bit so an x86 DLL cannot shadow the right one.
        if (-not $index.ContainsKey($key) -or $_.FullName -match '64') {
            $index[$key] = $_.FullName
        }
    }
}

if (-not $Quiet) {
    Write-Host "==> Indexed $($index.Count) candidate DLLs from $($SearchRoots.Count) root(s)" -ForegroundColor Cyan
}

# ----------------------------------------------------------------- the closure

function Get-Dependents {
    param([string]$Path)

    $previous = $ErrorActionPreference
    try {
        # dumpbin writes its banner to stdout, but PowerShell 5.1 still promotes any
        # stderr byte to a terminating error under 'Stop'.
        $ErrorActionPreference = 'Continue'
        & $dumpbin.FullName /dependents $Path 2>&1 |
            Select-String -Pattern '^\s+\S+\.dll$' |
            ForEach-Object { $_.Line.Trim() }
    }
    finally {
        $ErrorActionPreference = $previous
    }
}

function Test-SystemDll {
    param([string]$Name)

    # API sets are resolved by the loader's schema, not by a file on disk, so a
    # Test-Path miss on these is a false positive.
    if ($Name -like 'api-ms-*' -or $Name -like 'ext-ms-*') { return $true }
    return (Test-Path (Join-Path $env:SystemRoot "System32\$Name"))
}

$copiedTotal = 0

for ($pass = 1; $pass -le 8; $pass++) {
    $present = @{}
    Get-ChildItem $StageDir -Filter '*.dll' | ForEach-Object { $present[$_.Name.ToLower()] = $true }

    $visited = @{}
    $unresolved = @{}
    $queue = New-Object System.Collections.Queue
    $queue.Enqueue('occt_shim.dll')

    while ($queue.Count -gt 0) {
        $current = $queue.Dequeue()
        $lower = $current.ToLower()
        if ($visited.ContainsKey($lower)) { continue }
        $visited[$lower] = $true

        $path = Join-Path $StageDir $current
        if (-not (Test-Path $path)) { continue }

        foreach ($dep in Get-Dependents $path) {
            $depLower = $dep.ToLower()
            if ($present.ContainsKey($depLower)) { $queue.Enqueue($dep); continue }
            if (Test-SystemDll $dep) { continue }

            if (-not $unresolved.ContainsKey($depLower)) { $unresolved[$depLower] = @() }
            $unresolved[$depLower] += $current
        }
    }

    if ($unresolved.Count -eq 0) {
        if (-not $Quiet) {
            Write-Host "==> Dependency closure complete: nothing unresolved" -ForegroundColor Green
            if ($copiedTotal -gt 0) { Write-Host "    copied $copiedTotal dependency DLL(s)" -ForegroundColor DarkGray }
        }

        if ($Prune) {
            # $visited holds exactly the transitive closure reached from
            # occt_shim.dll, in lower case.
            $keep = @{}
            foreach ($name in $visited.Keys) { $keep[$name] = $true }
            foreach ($name in $AlwaysKeep) { $keep[$name.ToLower()] = $true }

            $before = 0
            $removed = 0
            $freed = 0L

            foreach ($file in Get-ChildItem $StageDir -Filter '*.dll') {
                $before++
                if (-not $keep.ContainsKey($file.Name.ToLower())) {
                    $freed += $file.Length
                    Remove-Item -LiteralPath $file.FullName -Force
                    $removed++
                }
            }

            if (-not $Quiet) {
                Write-Host ("==> Pruned {0} of {1} DLLs, freeing {2:N1} MB" -f `
                        $removed, $before, ($freed / 1MB)) -ForegroundColor Green
                Write-Host "    $($before - $removed) remain (the closure of occt_shim.dll)" -ForegroundColor DarkGray
            }
        }

        return $true
    }

    # Resolve what we can this pass.
    $copiedThisPass = 0
    foreach ($name in @($unresolved.Keys)) {
        if ($index.ContainsKey($name)) {
            Copy-Item $index[$name] -Destination $StageDir -Force
            if (-not $Quiet) { Write-Host "    + $name" -ForegroundColor DarkGray }
            $copiedThisPass++
            $copiedTotal++
        }
    }

    if ($copiedThisPass -eq 0) {
        Write-Host ""
        Write-Host "==> UNRESOLVED DEPENDENCIES ($($unresolved.Count))" -ForegroundColor Red
        foreach ($name in ($unresolved.Keys | Sort-Object)) {
            $needers = ($unresolved[$name] | Sort-Object -Unique) -join ', '
            Write-Host ("    {0,-24} needed by {1}" -f $name, $needers) -ForegroundColor Yellow
        }
        Write-Host ""
        Write-Host "    Supply a search root containing these, e.g. an extracted" -ForegroundColor Gray
        Write-Host "    3rdparty-vc14-64 tree, via -SearchRoots." -ForegroundColor Gray
        return $false
    }
}

throw 'Dependency resolution did not converge after 8 passes'
