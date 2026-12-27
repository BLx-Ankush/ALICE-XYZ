$ErrorActionPreference='Stop'
$cli=Join-Path $env:KICAD_BIN 'kicad-cli.exe'
$t="$PSScriptRoot/../.cache/board1"
$e="$PSScriptRoot/exports"
$b="$PSScriptRoot/pelvis_power_board/alice_pelvis_power"
function Invoke-BoardCli {
    & $cli @args
    if ($LASTEXITCODE -ne 0){throw "KiCad failed $args"}
}
Invoke-BoardCli sch erc --format json --severity-all --exit-code-violations -o "$e/board1_erc.json" "$b.kicad_sch"
Invoke-BoardCli pcb drc --schematic-parity --severity-all --exit-code-violations --format json -o "$e/board1_drc.json" "$b.kicad_pcb"
Invoke-BoardCli sch export pdf -o "$e/board1_schematic.pdf" "$b.kicad_sch"
Invoke-BoardCli pcb export gerbers -o "$t/fab/" --layers "F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,F.Paste,B.Paste,Edge.Cuts" "$b.kicad_pcb"
Invoke-BoardCli pcb export drill -o "$t/fab/" --excellon-separate-th "$b.kicad_pcb"
Compress-Archive -Path "$t/fab/*" -DestinationPath "$e/board1_pelvis_gerbers.zip" -Force
Invoke-BoardCli pcb export svg --mode-single --page-size-mode 2 --layers "F.Cu,F.Silkscreen,Edge.Cuts" -o "$e/board1_top.svg" "$b.kicad_pcb"
Invoke-BoardCli pcb export svg --mode-single --page-size-mode 2 --mirror --layers "B.Cu,B.Silkscreen,Edge.Cuts" -o "$e/board1_bottom.svg" "$b.kicad_pcb"
Invoke-BoardCli pcb export step -f --user-origin 100x75mm -o "$e/board1_pelvis.step" "$t/with_models.kicad_pcb"
