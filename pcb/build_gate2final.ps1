# Invoke in a private PowerShell process from the ALICE root.
param([switch]$VerifyOnly)
$ErrorActionPreference='Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)
$py='C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe'
$K='C:\Users\NSPIRA\AppData\Local\Programs\KiCad\10.0'
$bin="$K\bin"
$libs="$K\share\kicad"
$env:KICAD_BIN=$bin
$t=(Resolve-Path .cache).Path+'\board2'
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

$cli="$bin/kicad-cli.exe"
$vendor=".cache/board1/vendor"
New-Item -Type Directory -Force -Path .cache/power2 | Out-Null
$env:OPENBLAS_NUM_THREADS='1'
Invoke-Stage $py -B pcb/gate2final/snapshot.py
if(!$VerifyOnly){Invoke-Stage $py -B cad/run_precision.py fc pcb/gate2_interfaces.py}
if(!$VerifyOnly -and !(Test-Path "$vendor/ziglang/zig.exe")){
    Invoke-Stage uv pip install --python $py --target $vendor --no-deps sexpdata==1.0.2 shapely==2.2.0 ziglang==0.13.0
}
if(!$VerifyOnly){
    Invoke-Stage ".cache/board1/vendor/ziglang/zig.exe" cc -O3 -shared pcb/maze.c -o ".cache/board1/maze.dll"
    Invoke-Stage $py -B pcb/schematic.py
    Invoke-Stage "$bin/python.exe" -B pcb/place.py
    Invoke-Stage $py -B pcb/route.py
    Invoke-Stage $py -B pcb/patch_copper.py
    Invoke-Stage "$bin/python.exe" -B pcb/finish.py
    # SWIG SaveBoard writes a default adjacent project. Restore the project rule set.
    Invoke-Stage $py -B pcb/schematic.py
    Invoke-Stage $py -B cad/run_precision.py fc pcb/models.py
    Invoke-Stage $py -B pcb/gate2final/bom1.py
    & ./pcb/export.ps1
    Invoke-Stage $py -B pcb/spice/copper.py
    Invoke-Stage $py -B pcb/spice/sim_board1_power.py
    Invoke-Stage $py -B cad/run_precision.py fc pcb/verify_board1_3d_fit.py
}
if(!$VerifyOnly){
    $i=2
    $env:ALICE_BOARD=$i
    $work=".cache/board$i"
    New-Item -Type Directory -Force -Path "$work/fab" | Out-Null
    $x=85
    $y=65
    Invoke-Stage "$vendor/ziglang/zig.exe" cc -O3 "-DNX=$x" "-DNY=$y" -shared pcb/gate2b/grid.c -o "$work/maze.dll"
    Invoke-Stage $py -B pcb/gate2b/sch.py
    Invoke-Stage "$bin/python.exe" -B pcb/gate2b/layout.py
    Invoke-Stage $py -B pcb/gate2b/router.py
    Invoke-Stage $py -B pcb/gate2b/widen.py
    Invoke-Stage "$bin/python.exe" -B pcb/gate2b/fill.py
    Invoke-Stage $py -B pcb/gate2b/sch.py
    & ./pcb/gate2b/export2.ps1 -Id $i
}
if(!$VerifyOnly){
    foreach($s in 'b2_copper','sim_board2_power','b2_plot'){Invoke-Stage $py -B "pcb/spice/$s.py"}
    foreach($s in 'verify_all_3boards_3d_fit','render_gate2'){Invoke-Stage $py -B cad/run_precision.py fc "pcb/$s.py"}
}
foreach($i in 1,2){
    $stem=@{1='pelvis_power_board/alice_pelvis_power';2='torso_expression_board/alice_torso_manip'}[$i]
    $tag="board$i"
    $work=".cache/board$i"
    Invoke-Stage $cli sch erc --severity-all --format json --exit-code-violations -o "$work/final_erc.json" "pcb/$stem.kicad_sch"
    Invoke-Stage $cli pcb drc --severity-all --schematic-parity --format json --exit-code-violations -o "$work/final_drc.json" "pcb/$stem.kicad_pcb"
    foreach($check in 'erc','drc'){
        $file="$work/final_$check.json"
        $dest="pcb/exports/$($tag)_$check.json"
        if(!$VerifyOnly){Copy-Item -LiteralPath $file -Destination $dest -Force}
    }
}
if($VerifyOnly){Invoke-Stage $py -B pcb/gate2final/status.py --verify}
else{Invoke-Stage $py -B pcb/gate2final/status.py}
