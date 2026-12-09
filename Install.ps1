param([string]$Install = 'C:\TOTK PC RECOMP\build-cache')
$ErrorActionPreference = 'Stop'
$Root = (Resolve-Path -LiteralPath $Install).Path
$Scripts = Join-Path $PSScriptRoot 'scripts'
if (Get-Process -Name totk -ErrorAction SilentlyContinue) { throw 'Close TOTK before installation.' }
$Exe = Join-Path $Root 'totk.exe'
$Archive = Join-Path $Root 'build-kit\runtime\libtotkrt.a'
$Built = Join-Path $Root 'build-cache\work\build\totk.exe'
$Launcher = Join-Path $Root 'Launch TOTK with DSU.cmd'
$Profile = Join-Path $Root 'dsu_calibration.cfg'
foreach ($f in @($Exe,$Archive,(Join-Path $Root 'build-cache\work\build\build.ninja'))) {
    if (!(Test-Path -LiteralPath $f -PathType Leaf)) { throw "Missing $f. Run normal Recomp setup first." }
}
function Run-Python([string]$Script,[string[]]$Arguments) {
    & py (Join-Path $Scripts $Script) @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Script failed ($LASTEXITCODE). Stop here; do not run subsequent patches." }
}
# Python reads the binaries in small chunks, avoiding loading large executables into PowerShell.
$Probe = @'
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
from totk_gyro_calibrator import contains, MARKER, DSU
p, a = map(Path, sys.argv[2:4])
if contains(p, MARKER) and contains(a, MARKER): print('V9')
elif any(contains(f, m) for f in (p,a) for m in (MARKER,DSU)): print('PARTIAL')
else: print('STOCK')
'@
$State = & py -c $Probe $Scripts $Exe $Archive
if ($LASTEXITCODE -ne 0) { throw 'Unable to inspect runtime.' }
if ($State -eq 'V9') { Run-Python 'totk_gyro_calibrator.py' @('--install',$Root); return }
if ($State -ne 'STOCK') { throw 'An existing or partial DSU patch was detected. This installer requires a clean v0.5.2 v3 build or an existing complete V9 installation.' }
foreach ($d in @('dsu-original-backup','dsu-before-fusion-v4','dsu-before-attitude-v7','dsu-before-attitude-v8','dsu-before-calibration-v9','dsu-before-smoothing')) {
    if (Test-Path -LiteralPath (Join-Path $Root $d)) { throw "Existing patch backup $d found. Do not overwrite it." }
}
$Backup = Join-Path (Split-Path $Root -Parent) ('totk-gyro-preinstall-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
New-Item -ItemType Directory -Path $Backup | Out-Null
Copy-Item -LiteralPath $Exe -Destination (Join-Path $Backup 'totk.exe')
Copy-Item -LiteralPath $Archive -Destination (Join-Path $Backup 'libtotkrt.a')
if (Test-Path -LiteralPath $Built) { Copy-Item -LiteralPath $Built -Destination (Join-Path $Backup 'build-totk.exe') }
if (Test-Path -LiteralPath $Launcher) { Copy-Item -LiteralPath $Launcher -Destination (Join-Path $Backup 'launcher.cmd') }
if (Test-Path -LiteralPath $Profile) { Copy-Item -LiteralPath $Profile -Destination (Join-Path $Backup 'dsu_calibration.cfg') }
Write-Host "Pre-install backup: $Backup"
try {
    Run-Python 'totk_dsu_patch.py' @('--install',$Root,'--no-rebuild')
    Run-Python 'totk_dsu_relink.py' @('--install',$Root)
    # V3 smoothing is optional; preserve the final calibration's ability to work without it.
    Run-Python 'totk_dsu_fusion_v4.py' @('--install',$Root)
    $Lines = @('@echo off','cd /d "%~dp0"','set "TOTK_DSU=1"','set "TOTK_DSU_SLOT=0"','set "TOTK_DSU_GYRO_MAP=1,2,3"','set "TOTK_DSU_ACCEL_MAP=-1,-2,-3"','set "TOTK_DSU_GRAVITY_GAIN=0"','start "" "%~dp0totk.exe"')
    Set-Content -LiteralPath $Launcher -Value $Lines -Encoding ASCII
    Run-Python 'totk_dsu_attitude_v7.py' @('--install',$Root)
    Run-Python 'totk_dsu_roll_v8.py' @('--install',$Root)
    Run-Python 'totk_gyro_calibrator.py' @('--runtime','--install',$Root)
} catch {
    Write-Warning "Installation stopped. Original files remain backed up at $Backup. Do not rerun blindly. $($_.Exception.Message)"
    throw
}
Run-Python 'totk_gyro_calibrator.py' @('--install',$Root)
