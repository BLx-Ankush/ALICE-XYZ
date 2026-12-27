"""Capture cable results during each OCCT intersection audit."""
from precision_motion import *
import release_loops as rl
import knee_service as ks
def involved(n):return rl.isloom(n) or ks.dynamic(n) or n.startswith(('thigh_','shank_')) and n.endswith('_clip')
def capture(mode,part,checks):
    names=['loom_'+k+'_'+s for k in ['arm','hip'] for s in 'LR']
    rows={}
    for n in names:
        s=part(n)
        hip='hip' in n
        faces=[f.Surface for f in s.Faces]
        arcs=[c.MajorRadius for c in faces if isinstance(c,Part.Toroid)]
        jacket=3. if hip else 2.2
        r1,r2=jacket+.95,jacket+.1
        boot=8*math.pi*((r1**2+r2**2+r1*r2)/3-jacket**2)
        length=(s.Volume-boot)/(math.pi*jacket**2)
        side=n[-1]
        targets=['pelvis_pcb_board1','pelvis','thigh_'+side] if hip else ['torso_pcb_board2','torso','forearm_'+side]
        tests=[x for x in checks if n in x[:2]]
        radii=[c.Radius for c in faces if isinstance(c,Part.Cylinder)]
        ok=(s.isValid() and len(s.Solids)==1 and len(tests)>0 and min(arcs)>=(15 if hip else 12)
           and max(abs(x-jacket) for x in radii)<1e-6 and len(arcs)==5 and any(isinstance(f,Part.Cone) for f in faces))
        rows[n]=dict(lead_mm=5.5 if hip else 3.8,protected_od_mm=2*jacket,centerline_mm=length,radii_mm=arcs,
            terminals=targets,boolean_tests=len(tests),intersections_mm3=[x for x in tests if x[2]!=0],passed=bool(ok and all(x[2]==0 for x in tests)))
    bends={}
    splits={}
    for side in 'LR':
        wires=[part(k+'_'+side+'_wire') for k in ['thigh','shank']]
        bends[side]=min(f.Surface.MajorRadius for s in wires for f in s.Faces if isinstance(f.Surface,Part.Toroid))
        splits[side]=wires[0].distToShape(wires[1])[0]
    peak=max(x[2] for x in checks)
    return dict(pose=mode,limbs=rows,checked=len(checks),bend_mm=bends,split_gap_mm=splits,peak_overlap_mm3=peak,
        collisions=[x for x in checks if x[2]!=0],total_overlap_mm3=sum(x[2] for x in checks),
        passed=bool(peak==0 and all(x['passed'] for x in rows.values()) and min(bends.values())>=15 and max(splits.values())<1e-6))
def publish():
    six=read(OUT/'pose_audit.json')
    random=read(DIR/'sweep.json')
    source=sha(FULL)
    assert random['assembly']==source and all(p['assembly_sha256']==source for p in six.values())
    rows=[p['clashes']['service'] for p in six.values()]+[p['service'] for p in random['poses']]
    assert len(rows)==31
    diff={n:np.ptp([d['limbs'][n]['centerline_mm'] for d in rows]) for n in rows[0]['limbs']}
    data=dict(assembly=source,length_variation_mm=diff,records=rows,
        passed=all(r['passed'] for r in rows) and max(diff.values())<.0001,
        method='Direct OCCT common volumes of all candidate pairs against both adaptive arm, hip and knee jackets, clips and boots. Length from swept volume less frustum excess. Same geometry as the full-body sweep.')
    write(DIR/'service_final.json',data)
    write(DIR/'limb_wiring.json',dict(assembly=source,records={str(x['pose']):x['limbs'] for x in rows},length_variation_mm=diff,passed=data['passed']))
    print('service verification',data['passed'],diff,flush=True)
if __name__=='__main__':publish()
