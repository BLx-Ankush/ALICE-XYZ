"""Final assembly hardware and routing, in standing world coordinates (mm)."""
import FreeCAD as App
import Part
from pathlib import Path
import json
import build_pass1a_base_torso as base
import build_pass1b_head as head
import pass1a_config as cfg
V=App.Vector
X,Y,Z=V(1,0,0),V(0,1,0),V(0,0,1)
TMP=cfg.CACHE_ROOT/'precision'

def drill(s,a,b,r=2.65):
    direction=b-a
    return s.cut(Part.makeCylinder(r,direction.Length,a,direction))

def adapt(parts):
    def get(n):return parts[n][0]
    def put(n,s):
        if not s.isValid() or s.Volume<=0 or not s.Solids:
            raise ValueError(n)
        print('update',n,len(s.Solids),s.Volume,flush=True)
        parts[n]=(s,parts[n][1])
    p,_=base.build_pelvis_parts(precision=True)
    for n in ('pelvis','cliff_tof_RL','cliff_tof_RR'):
        put(n,base.trans(p[n][0],0,0,195))
    face=head.build_head_shell_parts()
    for n in ['head_eye_L','head_eye_R','head_imu']:
        put(n,base.trans(face[n][0],0,0,395.05))
    # M3 mounting lugs retain the nominal board outline between the corners.
    # Physical M3 clearance and blind tap pilots in separate brass standoffs.
    for board,posts,parent,u,origins in [
        ('pelvis_pcb_board1','pelvis_pcb1_standoffs','pelvis',Z,
         [V(-24+sx*42.5,sy*30,210.6) for sx in (-1,1) for sy in (-1,1)]),
        ('torso_pcb_board2','torso_pcb2_standoffs','torso',X,
         [V(-12.4,sy*42.5,304.55+sz*32.5) for sy in (-1,1) for sz in (-1,1)])]:
        plate=get(board)
        bracket=get(parent)
        pillars=[]
        for site in origins:
            plate=plate.fuse(Part.makeCylinder(3.2,1.6,site,u))
            plate=drill(plate,site-u,site+3*u,1.65)
            pillar=Part.makeCylinder(3,5,site-5.05*u,u)
            pillars.append(drill(pillar,site-4.55*u,site+u,1.25))
            if u==Z:bracket=drill(bracket,site-5.1*u,site+2*u,3.4)
        if board=='torso_pcb_board2':
            floor_mount([plate,*pillars])
        put(board,plate.removeSplitter())
        put(posts,Part.makeCompound(pillars))
        put(parent,bracket)
    # Close the 1 mm overhead battery slack with two stops over the door rails.
    pod=get('pelvis')
    for x in [-70.,30.]:
        pod=pod.fuse(base.box(x,x+12,-28,28,201.5,202.8))
    # Bring the two bus bundles into one annular rear spine, clear of the
    # forward scan. 7.8 mm OD at R80 leaves >354 degrees unobstructed.
    spine=base.cyl_z(-80,0,233,267,3.9).cut(base.cyl_z(-80,0,232,268,2.65))
    put('torso_waist_aero_ribs',spine)
    pod=drill(pod,V(-83,0,219),V(-55,0,219))
    pod=drill(pod,V(-80,0,216),V(-80,0,234))
    put('torso_waist_skirt',drill(get('torso_waist_skirt'),V(-80,0,230),V(-80,0,234)))
    for n in ('torso_rear_service_shell','torso'):
        wall=drill(get(n),V(-80,0,266),V(-80,0,273.5))
        wall=drill(wall,V(-83,0,270.55),V(2,0,270.55))
        put(n,wall)
    for side,sy in [('L',1),('R',-1)]:
        # Terminal bores into the shoulder shoe and hip motor bay.
        pod=drill(pod,V(0,sy*29,216.5),V(0,sy*56,216.5))
        n='shoulder_mount_'+side
        shoe=get(n).fuse(base.box(-1,9,min(sy*96,sy*103),max(sy*96,sy*103),289,324))
        for k,sh in [('torso',get('torso')),(n,shoe)]:
            sh=drill(sh,V(4,sy*36,319.05),V(4,sy*102.3,319.05))
            if k=='torso':
                sh=drill(sh,V(0,sy*64,341.25),V(0,sy*105,341.25),1.4)
            if k==n:
                sh=drill(sh,V(4,sy*99.5,290),V(4,sy*99.5,322))
                sh=drill(sh,V(4,sy*96.6,293),V(4,sy*112,293))
            put(k,sh)
    put('pelvis',pod)
    return parts

def floor_mount(pieces):
    # A vertical corner lug intrudes into the swept Stewart crank. Index
    # Board 2 and its four pedestals together to the Z270.05 floor.
    for piece in pieces:
        piece.rotate(V(-12.4,0,304.55),Y,-90.)
        piece.translate(V(35.4,0,-29.4))

if __name__=='__main__':
    from audit_gate1_zero_gap_freeze import load,read,OUT
    original=load(TMP/'upgrade.FCStd')
    colors=read(OUT/'standing_neutral_stl/part_colors.json')
    p={k:(s,colors[k]['color_key']) for k,s in original.items()}
    adapt(p)
    changes=[k for k,(s,c) in p.items() if s is not original[k]]
    for k in changes:
        p[k][0].exportBrep(str(TMP/(k+'.brp')))
    (TMP/'changes.json').write_text(json.dumps(changes))
    print('saved revisions',changes,flush=True)

