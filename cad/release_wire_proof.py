"""Check the actual jacketed sweeps in each configured and random pose."""
from service_check import *
import release_loops as rl
import build_pass1b_arms as a
import verify_full_alice_gate1 as life
def measure(mode,place,boxes):
    data={}
    for n in boxes:
        if not rl.isloom(n):continue
        side=n[-1]
        hip='hip' in n
        s=place(n)
        faces=[f.Surface for f in s.Faces]
        arcs=[f.MajorRadius for f in faces if isinstance(f,Part.Toroid)]
        jacket=3. if hip else 2.2
        radii=[c.Radius for c in faces if isinstance(c,Part.Cylinder)]
        r1,r2=jacket+.95,jacket+.1
        boot=8*math.pi*((r1**2+r2**2+r1*r2)/3-jacket**2)
        length=(s.Volume-boot)/(math.pi*jacket**2)
        targets=['pelvis_pcb_board1','pelvis','thigh_'+side] if hip else ['torso_pcb_board2','torso','forearm_'+side]
        gaps={k:s.distToShape(place(k))[0] for k in targets}
        hits={}
        count=0
        # Use the posed envelopes of individual faces to eliminate remote bodies.
        patches=[f.BoundBox for f in s.Faces]
        for k,b in boxes.items():
            if k==n or not any(f.intersect(b) for f in patches) and not boxes[n].intersect(b):continue
            if not boxes[n].intersect(b):continue
            o=place(k)
            if not s.BoundBox.intersect(o.BoundBox):continue
            common=s.common(o)
            count+=1
            vol=abs(common.Volume)
            if vol>0 or not np.isfinite(vol):hits[k]=vol
        ok=(s.isValid() and len(s.Solids)==1 and not hits and max(gaps.values())<=.5 and min(arcs)>=(15 if hip else 12)
            and max(abs(x-jacket) for x in radii)<1e-6 and len(arcs)==5 and any(isinstance(f,Part.Cone) for f in faces))
        data[n]=dict(passed=ok,diameter_mm=2*jacket,lead_mm=5.5 if hip else 3.8,centerline_mm=length,radii_mm=arcs,
            boolean_tests=count,intersections_mm3=hits,interface_gaps_mm=gaps)
        if not ok:print('FAIL',mode,n,data[n],flush=True)
    print('wires',mode,{n:round(d['centerline_mm'],5) for n,d in data.items()},flush=True)
    return data
def check():
    B=ROOT/'.cache/release1'
    trial='trial' in sys.argv
    src=B/'stage'/FULL.name if trial else FULL
    C=read(B/'colors.json') if trial else read(OUT/'standing_neutral_stl/part_colors.json')
    p=load(src)
    frames=bodies()
    records={}
    def save():
        lengths={n:[v[n]['centerline_mm'] for v in records.values()] for n in records[next(iter(records))]}
        ok=len(records)==31 and len(lengths)==4 and all(np.ptp(vals)<.0001 for vals in lengths.values()) and all(d['passed'] for v in records.values() for d in v.values())
        write((B if trial else DIR)/'limb_wiring.json',dict(assembly=sha(src),records=records,passed=ok,
            length_variation_mm={n:np.ptp(v) for n,v in lengths.items()},min_bend_mm={n:min(min(v[n]['radii_mm']) for v in records.values()) for n in lengths},
            method='OCCT common volumes of complete posed jackets and strain reliefs against each overlapping body. Centerline length recovered from swept volume after subtracting frustum excess. Board to limb channel endpoints, with 0.5 mm maximum terminal seating gap.'))
    neutral={k:(s,C[k]['color_key']) for k,s in p.items()}
    for mode in a.MODES:
        if trial:parts=a.assemble(mode,-21.537 if mode==a.MODES[3] else 0,mode==a.MODES[3],neutral)[0]
        else:parts=life.setup(mode,neutral)[0]
        records[mode]=measure(mode,lambda n:parts[n][0],{k:s.BoundBox for k,(s,c) in parts.items()})
        save()
    for i,(q,h) in enumerate(draw()):
        tr,tube,swing=pose(p,frames,q,h)
        moved=route_pose(p,frames,tr)[0]
        moved.update(rl.get_angles(tr))
        moved['stewart_umbilical']=tube
        def place(n):
            if n not in moved:
                s=p[n].copy()
                s.transformShape(App.Matrix(*tr[n].flatten()),False)
                moved[n]=s
            return moved[n]
        records[str(i)]=measure(i,place,{n:place(n).BoundBox for n in p})
        save()
if __name__=='__main__':check()
