from service_check import *
import verify_full_alice_gate1 as life
def stair():
    source=sha(FULL)
    neutral=life.neutral_parts()
    mode=life.MODES[4]
    p,sol,pc=life.setup(mode,neutral)
    changed=[n for n in p if ks.dynamic(n)]
    obstacles={'top_step':Part.makeBox(260,397,170,V(0,-198.5,-10)),
               'floor':Part.makeBox(260,397,10,V(-260,-198.5,-10))}
    rows={}
    for n in changed:
        a=p[n][0]
        hits={}
        for k,b in [(k,s) for k,(s,_) in p.items() if n!=k]+list(obstacles.items()):
            if a.BoundBox.intersect(b.BoundBox):
                vol=abs(a.common(b).Volume)
                if vol>0:hits[k]=vol
        radii=[f.Surface.MajorRadius for f in a.Faces if isinstance(f.Surface,Part.Toroid)]
        rows[n]=dict(radii_mm=radii,overlap_mm3=hits,terrain_gaps_mm={k:a.distToShape(b)[0] for k,b in obstacles.items()})
        print(n,rows[n],flush=True)
    result=dict(assembly=source,parts=rows,passed=not any(d['overlap_mm3'] for d in rows.values()) and min(r for d in rows.values() for r in d['radii_mm'])>=15)
    write(DIR/'stair_loop.json',result)
    if result['passed'] and 'publish' in sys.argv:
        print('updating stair',flush=True)
        reports=read(OUT/'pose_audit.json')
        row=reports[mode]
        assert row['assembly_sha256']==source and row['passed']
        row['balance']=life.balance(p,pc,mode)
        row['optics']=life.optics(p,pc)
        row['mates']=life.mating(p,mode,read(ROOT/'docs/KINEMATIC_TREE.json'),{})
        row['clashes']=life.clashes(p,mode,set())
        row['passed']=all(row[k]['passed'] for k in ('balance','optics','mates','capture','clashes')) and row['ik_ok'] and not row['invalid']
        print('stair pass',row['passed'],flush=True)
        life.scene(p,neutral,mode)
        write(OUT/'pose_audit.json',reports)
        write(OUT/'interferences.json',{n:r['clashes'] for n,r in reports.items()})
        summary=read(DIR/'service_final.json')
        for item in summary['records']:
            if item['pose']==mode:
                item['bend_mm']['L']=min(rows['shank_L_wire']['radii_mm'])
                item['terrain_recheck']='stair_loop.json'
        write(DIR/'service_final.json',summary)
if __name__=='__main__':stair()
