# Invoke in a private PowerShell process from the ALICE root.
param([switch]$VerifyOnly)
$ErrorActionPreference='Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)
$py='C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe'
$K='C:\Users\NSPIRA\AppData\Local\Programs\KiCad\10.0'
$bin="$K\bin"
$libs="$K\share\kicad"
$env:KICAD_BIN=$bin
$t=(Resolve-Path .cache).Path+'\board1'
New-Item -Type Directory -Path $t -Force | Out-Null
foreach($var in 'TEMP','TMP','TMPDIR','XDG_CONFIG_HOME','XDG_CACHE_HOME','APPDATA','LOCALAPPDATA','HOME','USERPROFILE','KICAD_CONFIG_HOME','KICAD_CACHE_HOME','MPLCONFIGDIR','PIP_CACHE_DIR','PYTHONPYCACHEPREFIX'){
    Set-Item -Path "env:$var" -Value $t
}
$env:PYTHONUTF8='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:KICAD10_SYMBOL_DIR="$libs\symbols"
$env:KICAD10_FOOTPRINT_DIR="$libs\footprints"
$env:KICAD10_3DMODEL_DIR="$libs\3dmodels"
$env:ZIG_GLOBAL_CACHE_DIR="$t/zg"
$env:ZIG_LOCAL_CACHE_DIR="$t/zl"
$env:UV_CACHE_DIR="$t/uv"
$env:UV_PYTHON_INSTALL_DIR="$t/uvpy"
$env:FONTCONFIG_FILE="$t/local-fonts.conf"
'<fontconfig><dir>C:/Windows/Fonts</dir><cachedir>'+$t+'/fc</cachedir></fontconfig>' | Set-Content $env:FONTCONFIG_FILE -Encoding ascii
function Invoke-Stage {
    param($Program)
    & $Program @args
    if($LASTEXITCODE -ne 0){throw "Stage failed $Program $args"}
}
if(!$VerifyOnly){
    Invoke-Stage $py -B cad/run_precision.py fc pcb/frozen_board1.py
    if(!(Test-Path "$t/vendor/ziglang/zig.exe")){
        Invoke-Stage uv pip install --python $py --target "$t/vendor" --no-deps sexpdata==1.0.2 shapely==2.2.0 ziglang==0.13.0
    }
    Invoke-Stage "$t/vendor/ziglang/zig.exe" cc -O3 -shared pcb/maze.c -o "$t/maze.dll"
    Invoke-Stage $py -B pcb/schematic.py
    Invoke-Stage "$bin/python.exe" -B pcb/place.py
    Invoke-Stage $py -B pcb/route.py
    Invoke-Stage $py -B pcb/patch_copper.py
    Invoke-Stage "$bin/python.exe" -B pcb/finish.py
    # SWIG SaveBoard writes a default adjacent project. Restore the project rule set.
    Invoke-Stage $py -B pcb/schematic.py
    Invoke-Stage $py -B cad/run_precision.py fc pcb/models.py
    & ./pcb/export.ps1
    Invoke-Stage $py -B pcb/spice/copper.py
    Invoke-Stage $py -B pcb/spice/sim_board1_power.py
    Invoke-Stage $py -B cad/run_precision.py fc pcb/verify_board1_3d_fit.py
}
$b='pcb/pelvis_power_board/alice_pelvis_power'
$e='pcb/exports'
& "$bin/kicad-cli.exe" sch erc --format json --severity-all --exit-code-violations -o "$e/board1_erc.json" "$b.kicad_sch"
$erc=$LASTEXITCODE
& "$bin/kicad-cli.exe" pcb drc --schematic-parity --severity-all --exit-code-violations --format json -o "$e/board1_drc.json" "$b.kicad_pcb"
$drc=$LASTEXITCODE
@{erc=$erc;drc=$drc} | ConvertTo-Json | Set-Content "$t/cli_exit.json" -Encoding UTF8
Invoke-Stage $py -B pcb/status_board1.py
if($erc -or $drc){throw 'KiCad check failed'}
if(-not (Get-Content "$e/gate2a_status.json" -Raw|ConvertFrom-Json).release_ready){Write-Warning 'Review package only. See gate2a_status.json for release holds.'}
