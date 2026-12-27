"""Extract Board 1 constraints from saved OCCT geometry. Never save the source document."""
import FreeCAD as App, Part, hashlib,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'pcb/exports'
CACHE=ROOT/'.cache/board1'
FROZEN=ROOT/'cad/exports/gate1_final'
V=App.Vector
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def integrity():
    ledger=json.loads((FROZEN/'release_sha256.json').read_text())
    bad=[k for k,h in ledger.items() if not (ROOT/k).exists() or digest(ROOT/k)!=h]
    assert not bad and len(ledger)==361,bad
    return dict(verified=len(ledger),sha256=digest(FROZEN/'release_sha256.json'))
def get():
    doc=App.openDocument(str(ROOT/'cad/ALICE_Full_23DOF_Assembly.FCStd'))
    try:return {o.Name:o.Shape.copy() for o in doc.Objects if hasattr(o,'Shape')}
    finally:App.closeDocument(doc.Name)
def bounds(s):
    b=s.optimalBoundingBox()
    return [round(x,6) for x in [b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax]]
def inspect(p):
    board=p['pelvis_pcb_board1']
    data=dict(integrity=integrity(),frame='standing world mm, PCB X forward, PCB Y toward right, top components +Z',parts={})
    for key in ('pelvis_pcb_board1','pelvis_pcb1_standoffs','battery_4s1p_lifepo4','pelvis_charge_port','torso_waist_aero_ribs','drive_kickstand_pitch','loom_hip_L','loom_hip_R'):
        s=p[key]
        data['parts'][key]=dict(bounds=bounds(s),center=list(s.CenterOfGravity))
    for name,key,r in [('holes','pelvis_pcb_board1',1.65),('posts','pelvis_pcb1_standoffs',1.25)]:
        data[name]=sorted([list(f.Surface.Center) for f in p[key].Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-r)<1e-6])
    data['leads']={}
    for side in 'LR':
        faces=[f for f in p['loom_hip_'+side].Faces if isinstance(f.Surface,Part.Plane) and abs(f.Area-math.pi*9)<.00001]
        f=min(faces,key=lambda f:f.distToShape(board)[0])
        data['leads'][side]=dict(xyz=list(f.CenterOfMass),axis=list(f.normalAt(0,0)))
    data['lid']={}
    for x in range(-64,18,10):
        for y in range(-28,30,7):
            section=p['pelvis'].common(Part.makeLine(V(x,y,202),V(x,y,236)))
            data['lid'][str((x,y))]=sorted(round(v.Point.z,4) for v in section.Vertexes)
    (OUT/'board1_frozen_interfaces.json').write_text(json.dumps(data,indent=2))
    for k,v in data.items():
        if k!='lid':print(k,v)
    print(sorted({str(v) for v in data['lid'].values()})[:12])
if __name__=='__main__':inspect(get())
