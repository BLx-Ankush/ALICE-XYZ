from pathlib import Path
import sys,os
ROOT=Path(__file__).resolve().parents[2]
D=ROOT/'pcb'
idx=int(os.environ['ALICE_BOARD'])
assert idx in (2,3,4)
head=idx!=2
B=D/('head_satellite_board' if head else 'torso_expression_board')
name='alice_head_hub' if head else 'alice_torso_manip'
if idx==4:
    B=B/'crown'
    name='alice_crown_touch'
T=ROOT/'.cache'/f'board{idx}'
E=D/'exports'
Wmm,Hmm=(15,12) if idx==4 else (42,28) if head else (85,65)
sys.path.insert(0,str(ROOT/'.cache/board1/vendor'))
sys.path.append(str(D))
