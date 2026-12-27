from frozen_board1 import *
import re
D=ROOT/'pcb/pelvis_power_board'
def make(k):
    if k.startswith('Fuse'):return Part.makeBox(7.45,5.1,3.1,V(-3.725,-2.55,0))
    if k.startswith('L_'):return Part.makeBox(6.3,6.3,3,V(-3.15,-3.15,0))
    n=int(k.split('1x0')[1][0])
    span=(n-1)*3
    b=Part.makeBox(span+7.1,6.35,9.9,V(-3.55,-3.55,0))
    b=b.cut(Part.makeBox(span+4,4.6,8,V(-2,-2.55,2.2)))
    pins=[Part.makeBox(.64,.64,13.1,V(3*i-.32,-.32,-3.2)) for i in range(n)]
    return b.multiFuse(pins+[Part.makeCylinder(.6,2.2,V(x,1.96,-2.2)) for x in [-3,span+3]])
f=(D/'alice_pelvis_power.kicad_pcb').read_text()
inventory={}
for s in set(re.findall(r'\(model "(.+?)"',f)):
    k=Path(s).stem
    if k.startswith(('Fuse_2920','L_6.3','Molex_Micro-Fit')):
        q=CACHE/(k+'.step')
        make(k).exportStep(str(q))
        f=f.replace(s,q.as_posix())
        inventory[k]='OCCT conservative proxy'
    else:inventory[k]='stock'
(OUT/'board1_step_models.json').write_text(json.dumps(inventory,sort_keys=True,indent=2))
(CACHE/'with_models.kicad_pcb').write_text(f,encoding='utf8')
