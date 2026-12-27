from precision_motion import *
import build_pass1b_arms as a, release_loops as rl
import shutil
B=ROOT/'.cache/release1'
BASE=B/'baseline'
PRIOR=BASE/'cad'/FULL.name
STAGE=B/'stage'
STAGE.mkdir(exist_ok=True)
C=read(BASE/'cad/exports/gate1_final/standing_neutral_stl/part_colors.json')
def stage():
    p=load(PRIOR)
    changes=set()
    def put(k,s,col):
        print(k,len(s.Solids),s.isValid(),round(s.Volume,4),flush=True)
        assert s.isValid() and len(s.Solids)==1
        p[k]=s
        changes.add(k)
        if k not in C:C[k]=dict(color_key=col,rgba=list(a.cfg.COLORS[col]))
    if 'reuse' not in sys.argv:
        pc=a.stance(a.MODES[0])
        head,sol=a.head.build_stewart_and_head_in_torso(pc)
        for n,(s,c) in a.body.pose_torso_parts(head,195).items():
            if n.startswith('drive_stewart') or (n.startswith('stewart_') and n.endswith('horn')) or n.startswith(('antenna_','spring_')):
                put(n,s,c)
                s.exportBrep(str(B/(n+'.brp')))
    else:
        for f in B.glob('*.brp'):
            s=Part.Shape()
            s.read(str(f))
            put(f.stem,s,None)
    for n,(s,c) in a.body.pose_torso_parts(a.pair(a.MODES[0]),195).items():
        if n.startswith('forearm_'):put(n,s,c)
    for key in ('torso','pelvis'):
        s=p[key]
        for x,z in [(39,295)] if key=='torso' else [(38,211)]:
            t=Part.makeLine(V(x,0,z),V(x,110,z)).common(s)
            print(key,'wall',[(v.Point.y) for v in t.Vertexes],flush=True)
    rl.openings(p)
    for k in ['pelvis','torso']:put(k,p[k],None)
    for n,s in rl.get_angles({k:np.eye(4) for k in p}).items():put(n,s,'amber_led')
    write(B/'colors.json',C)
    write(B/'changes.json',sorted(changes))
    import precision_publish as pub
    pub.C=C
    pub.STAGE=STAGE
    pub.save(FULL,p)
    print('STAGED',flush=True)
    seen=set()
    for n in sorted(changes):
        s=p[n]
        for k,t in p.items():
            if k==n or (k,n) in seen:continue
            seen.add((n,k))
            if not s.BoundBox.intersect(t.BoundBox):continue
            d=abs(s.common(t).Volume)
            if d>1e-8:print('CLASH',n,k,d,flush=True)
        if rl.isloom(n):
            print('gaps',n,[(k,s.distToShape(p[k])[0]) for k in (('torso','torso_pcb_board2','forearm_'+n[-1]) if 'arm' in n else ('pelvis','pelvis_pcb_board1','thigh_'+n[-1]))],flush=True)
if __name__=='__main__':stage()
