param([int]$Id)
$ErrorActionPreference='Stop'
$env:ALICE_BOARD=$Id
$cli=Join-Path $env:KICAD_BIN 'kicad-cli.exe'
$work=".cache/board$Id"
$board=@{2='torso_expression_board/alice_torso_manip';3='head_satellite_board/alice_head_hub';4='head_satellite_board/crown/alice_crown_touch'}[$Id]
$board="pcb/$board"
$tag=@{2='board2';3='board3';4='board3_crown'}[$Id]
$prefix="pcb/exports/$tag"
$part=@{2='board2_torso';3='board3_head';4='board3_crown'}[$Id]
function Invoke-Cli {
    & $cli @args
    if ($LASTEXITCODE){throw "KiCad failed $args"}
}
& $py -B cad/run_precision.py fc pcb/gate2b/models2.py
if($LASTEXITCODE){throw 'STEP library'}
Invoke-Cli sch erc --severity-all --format json --exit-code-violations -o "$($prefix)_erc.json" "$board.kicad_sch"
Invoke-Cli pcb drc --severity-all --schematic-parity --format json --exit-code-violations -o "$($prefix)_drc.json" "$board.kicad_pcb"
Invoke-Cli sch export pdf -o "$($prefix)_schematic.pdf" "$board.kicad_sch"
& pdftoppm -scale-to 7400 -singlefile -png "$($prefix)_schematic.pdf" "$($prefix)_schematic"
if ($LASTEXITCODE){throw 'PNG'}
Invoke-Cli pcb export gerbers -o "$work/fab/" --layers "F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,F.Paste,B.Paste,Edge.Cuts" "$board.kicad_pcb"
Invoke-Cli pcb export drill -o "$work/fab/" --excellon-separate-th "$board.kicad_pcb"
Compress-Archive -Path "$work/fab/*" -DestinationPath "pcb/exports/$($part)_gerbers.zip" -Force
Invoke-Cli pcb export step -f --user-origin 100x75mm -o "pcb/exports/$part.step" "$work/export.kicad_pcb"
@{erc=0;drc=0;schematic_parity=$true;severity='all'} | ConvertTo-Json | Set-Content "$work/cli_exit.json" -Encoding utf8
