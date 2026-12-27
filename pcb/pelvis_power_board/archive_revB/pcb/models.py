from frozen_board1 import *
import re
D=ROOT/'pcb/pelvis_power_board'
def make(k):
    if k.startswith('Fuse'):return Part.makeBox(7.45,5.1,3.1,V(-3.725,-2.55,0))
    if k.startswith('L_'):return Part.makeBox(6.3,6.3,3,V(-3.15,-3.15,0))
    if k.startswith('SolderWire'):
        return Part.makeCompound([Part.makeCylinder(.8,5,V(x,0,-3.2)) for x in (0,6)])
    if k.startswith('PowerPAK'):return Part.makeBox(6.15,5.15,1.2,V(-3.075,-2.575,0))
    if k.startswith('TSSOP'):return Part.makeBox(6.55,6.55,1.2,V(-3.275,-3.275,0))
    n=int(k.split('1x0')[1][0])
    span=(n-1)*2.5
    b=Part.makeBox(11.4,span+3.44,6.64,V(-1.02,-span-1.72,0))
    for i in range(n):
        b=b.cut(Part.makeBox(6,1.9,3.4,V(5,-i*2.5-.95,1.5)))
        b=b.fuse(Part.makeCylinder(.48,3.6,V(0,-2.5*i,-3.5)))
    return b
f=(D/'alice_pelvis_power.kicad_pcb').read_text()
inventory={}
for s in set(re.findall(r'\(model "(.+?)"',f)):
    k=Path(s).stem
    if k.startswith(('Fuse_2920','L_6.3','Molex_Nano','SolderWire','PowerPAK','TSSOP-20')):
        q=CACHE/(k+'.step')
        make(k).exportStep(str(q))
        f=f.replace(s,q.as_posix())
        inventory[k]='OCCT conservative proxy'
    else:inventory[k]='stock'
(OUT/'board1_step_models.json').write_text(json.dumps(inventory,sort_keys=True,indent=2))
(CACHE/'with_models.kicad_pcb').write_text(f,encoding='utf8')
