from precision_motion import *
from precision_delta import proof
import knee_service as ks
BACK=TMP/'before_service'
def route_pose(p,frames,tr):
    custom={}
    bends={}
    for s,sign in [('L',1),('R',-1)]:
        H,K,W=[V(*xform(np.array(tr[n]),frames[f]['origin'])) for n,f in [('pelvis','thigh_'+s),('thigh_'+s,'shank_'+s),('shank_'+s,'wheel_'+s+'_body')]]
        parts,r=ks.fit(H,K,W,sign,s)
        custom.update(parts)
        bends[s]=r
    return custom,bends
def test():
    target=TMP/'stage'/FULL.name if '--stage' in sys.argv else FULL
    p=load(target)
    a,b=proof(BACK/FULL.name),proof(target)
    changed=set(read(BACK/'changes.json'))
    assert set(a)==set(b) and {n for n in a if a[n]!=b[n]}==changed
    frames=bodies()
    names=list(p)
    boxes=np.array([fitbox(s) for s in p.values()])
    cached={}
    def check(tr,overlay,bends,title):
        nonlocal boxes
        if title=='standing_neutral':overlay={}
        matrices=np.array([tr[n] for n in names])
        placed={}
        for n,obj in overlay.items():
            i=names.index(n)
            placed[i]=obj
            matrices[i]=np.eye(4)
            boxes[i]=fitbox(obj)
        def place(i):
            if i not in placed:
                m=p[names[i]].copy()
                m.transformShape(App.Matrix(*matrices[i].ravel()),False)
                placed[i]=m
            return placed[i]
        bad=[]
        peak=0
        vol_sum=0
        count=0
        for i,j in broadphase(boxes,matrices):
            n,m=names[i],names[j]
            if not {n,m}&changed:continue
            key=(i,j,tuple((np.linalg.inv(matrices[i])@matrices[j]).round(9).ravel()))
            flex=ks.dynamic(n) or ks.dynamic(m)
            if not flex and key in cached:v=cached[key]
            else:
                v=abs(place(i).common(place(j)).Volume)
                if not flex:cached[key]=v
            count+=1
            if not math.isfinite(v) or v>1e-8:bad.append([n,m,v])
            peak=max(peak,v)
            vol_sum+=v
        print(title,count,bends,peak,bad,flush=True)
        return dict(pose=title,checked=count,bend_mm=bends,peak_overlap_mm3=peak,total_overlap_mm3=vol_sum,collisions=bad,passed=not bad and min(bends.values())>=15.)
    result=[]
    final=read(BACK/'verified_motion.json')
    assert sha(BACK/FULL.name)==final['assembly'] and final['passed']
    def save():
        write(DIR/'service_final.json',dict(assembly=sha(target),prior=final['assembly'],changed=sorted(changed),records=result,
             passed=len(result)==31 and all(r['passed'] for r in result)))
    for mode in ['standing_neutral','fold_to_carry_pod','stair_step_160mm','parked_0w_kickstand','forward_arm_grasp_250g','slope_horizon_level']:
        scene=read(OUT/'scenes'/mode/'scene.json')
        tr={n:np.array(scene[n]['transform']) for n in p}
        dynamic,bends=route_pose(p,frames,tr)
        result.append(check(tr,dynamic,bends,mode))
        save()
    for i,(q,h) in enumerate(draw()):
        tr,tube,swing=pose(p,frames,q,h)
        assert q==final['poses'][i]['command'] and h.tolist()==final['poses'][i]['head_mm_deg']
        dynamic,bends=route_pose(p,frames,tr)
        dynamic['stewart_umbilical']=tube
        result.append(check(tr,dynamic,bends,i))
        save()
if __name__=='__main__':test()
