# Run a bash script from this repository inside MSYS2 UCRT64 (used for the simavr and test harness builds).
#
#   powershell -File scripts/run-in-msys2.ps1 scripts/build-simavr.sh
#
# MSYS2 is found via $env:MSYS2_ROOT (default C:\msys64). Install it with:
#   winget install --id MSYS2.MSYS2
# On a fresh MSYS2 install, update it once first (in an MSYS2 shell): pacman -Syu
param(
    [Parameter(Mandatory = $true, Position = 0)][string]$Script
)
$ErrorActionPreference = 'Stop'

$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$msys = if ($env:MSYS2_ROOT) { $env:MSYS2_ROOT } else { 'C:\msys64' }
$bash = Join-Path $msys 'usr\bin\bash.exe'

if (-not (Test-Path $bash)) {
    throw "MSYS2 not found at '$msys'. Install it (winget install --id MSYS2.MSYS2) or set MSYS2_ROOT."
}

$env:MSYSTEM = 'UCRT64'
$env:CHERE_INVOKING = '1'

$rootUnix = (& $bash -lc "cygpath -u '$root'").Trim()
$packages = @(
    'base-devel', 'git',
    'mingw-w64-ucrt-x86_64-gcc', 'mingw-w64-ucrt-x86_64-make',
    'mingw-w64-ucrt-x86_64-libelf', 'mingw-w64-ucrt-x86_64-pkgconf'
) -join ' '

& $bash -lc "pacman -S --needed --noconfirm $packages && cd '$rootUnix' && bash '$Script'"
exit $LASTEXITCODE
