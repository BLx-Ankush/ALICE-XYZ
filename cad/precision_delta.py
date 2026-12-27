"""Replay all randomized candidate pairs involving a changed Board 2 support.
All other pairs require byte-identical BREP records and the same world placements.
"""
from precision_motion import *
import zipfile
def proof(src):
    with zipfile.ZipFile(src) as z:
        data=ET.fromstring(z.read('Document.xml'))
        return {o.get('name'):hashlib.sha256(z.read(o.find(".//Part").get('file'))).hexdigest()
                for o in data.findall('ObjectData/Object') if o.find(".//Part") is not None}
def compute():
    target=TMP/'stage'/FULL.name if '--stage' in sys.argv else FULL
    old=TMP/'vertical.FCStd'
    a,b=proof(old),proof(target)
    p=load(target)
    assert set(a)==set(b)==set(p),(len(a),len(b),len(p))
    changed={n for n in a if a[n]!=b[n]}
    print(changed,flush=True)
    assert changed=={'torso','torso_pcb_board2','torso_pcb2_standoffs'}
    frames=bodies()
    names=list(p)
    boxes=np.array([fitbox(s) for s in p.values()])
    cache={}
    results=[]
    for idx,(q,h) in enumerate(draw()):
        tr,tube,swing=pose(p,frames,q,h)
        T=np.array([tr[k] for k in names])
        boxes[names.index('stewart_umbilical')]=fitbox(tube)
        checks=0
        pairs=[]
        for i,j in broadphase(boxes,T):
            n,m=names[i],names[j]
            if not {n,m}&changed:continue
            key=(n,m,tuple((np.linalg.inv(T[i])@T[j]).round(9).ravel()))
            if 'stewart_umbilical' in (n,m):key=(n,m,idx)
            if key not in cache:
                def move(k):
                    if names[k]=='stewart_umbilical':return tube
                    s=p[names[k]].copy()
                    s.transformShape(App.Matrix(*T[k].flatten()),False)
                    return s
                cache[key]=abs(move(i).common(move(j)).Volume)
                checks+=1
            pairs.append([n,m,cache[key]])
        print(idx,checks,[x for x in pairs if x[2]>.001],flush=True)
        results.append(dict(index=idx,pairs=pairs,command=q,head=h.tolist(),checked=checks))
        write(DIR/'delta.json',dict(assembly=sha(target),previous=sha(old),changed=sorted(changed),poses=results))
def combine():
    orig=read(DIR/'sweep.json')
    if orig['assembly']==sha(FULL):return orig
    if (DIR/'service_final.json').exists():
        patch=read(DIR/'service_final.json')
        if patch['assembly']==sha(FULL):
            baseline=read(TMP/'before_service'/'verified_motion.json')
            assert baseline['assembly']==patch['prior'] and baseline['passed']
            baseline.update(assembly=sha(FULL),service_revision=patch['prior'],service_parts=patch['changed'],
                method='Same random commands and byte-identical unmodified geometry. Regenerated both loops and recomputed all candidate pairs touching the 14 modified parts. See service_final.json.')
            for step,extra in zip(baseline['poses'],patch['records'][6:]):
                assert extra['pose']==step['index']
                step['service_check']=extra
                step['collisions']+=extra['collisions']
                step['passed']=step['passed'] and extra['passed']
            baseline['passed']=patch['passed'] and all(q['passed'] for q in baseline['poses'])
            return baseline
    patch=read(DIR/'delta.json')
    assert patch['assembly']==sha(FULL) and orig['assembly']==patch['previous']
    assert len(orig['poses'])==len(patch['poses'])==25
    result=[]
    for a,b in zip(orig['poses'],patch['poses']):
        assert a['command']==b['command'] and a['head_mm_deg']==b['head'] and a['index']==b['index']
        keep=[c for c in a['collisions'] if not set(c[:2])&set(patch['changed'])]
        hits=keep+[c for c in b['pairs'] if c[2]>.001]
        peak=max([c[2] for c in b['pairs']]+[0])
        a['original_max_mm3']=a.pop('max_overlap_mm3')
        a.update(collisions=hits,delta_checks=b['checked'],delta_max_mm3=peak,max_overlap_upper_bound_mm3=max([.001,peak]+[x[2] for x in keep]),
                 passed=not hits and not a['limits'] and a['max_angle_deg']<=26 and a['max_error_mm']<=.02)
        result.append(a)
    return dict(assembly=sha(FULL),previous=orig['assembly'],changed=patch['changed'],seed=63023,
        method='Reused only unchanged pairs with identical serialized BReps and commands. Re-evaluated all candidates involving any changed BRep. Earlier failures retained in sweep.json.',
        poses=result,passed=all(a['passed'] for a in result))
if __name__=='__main__':compute()
