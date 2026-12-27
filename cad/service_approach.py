"""Constant-length roll-in trial in the reference frame of the stair posture."""
from service_check import *
import verify_full_alice_gate1 as life

def check():
    source=sha(FULL)
    mode='stair_step_160mm'
    neutral=life.neutral_parts()
    p,_,_=life.setup(mode,neutral)
    scene=read(OUT/'scenes'/mode/'scene.json')
    frames=bodies()
    h,k,w=[V(*xform(np.array(scene[n]['transform']),frames[f]['origin']))
           for n,f in [('pelvis','thigh_L'),('thigh_L','shank_L'),('shank_L','wheel_L_body')]]
    rows=[]
    for i in range(61):
        progress=i/60
        parts,_=ks.fit(h,k,w,1,'L',step_progress=progress)
        nosing=60-i
        step=Part.makeBox(260,397,170,V(nosing,-198.5,-10))
        obstacles={n:s for n,(s,_) in p.items() if n not in parts}
        obstacles.update(parts)
        obstacles['step']=step
        gaps={}
        radii=[]
        length=0
        hits=[]
        tested=0
        for n,s in parts.items():
            assert s.isValid() and len(s.Solids)==1
            if n.endswith('_wire'):
                length+=s.Volume/(math.pi*(ks.OD/2)**2)
                radii.extend(f.Surface.MajorRadius for f in s.Faces if isinstance(f.Surface,Part.Toroid))
            gaps[n]=s.distToShape(step)[0]
            assert fitbox(s)[2]>0
            for name,o in obstacles.items():
                if name==n or (name in parts and name<n):continue
                if not s.BoundBox.intersect(o.BoundBox):continue
                tested+=1
                vol=abs(s.common(o).Volume)
                if vol>0 or not math.isfinite(vol):hits.append((n,name,vol))
        split=parts['thigh_L_wire'].distToShape(parts['shank_L_wire'])[0]
        ok=not hits and min(gaps.values())>0 and min(radii)>=15 and abs(length-350)<1e-5 and split<1e-6
        row=dict(advance_mm=i,step_edge_x_mm=nosing,protected_length_mm=length,split_gap_mm=split,
                 bend_radii_mm=radii,terrain_gaps_mm=gaps,boolean_tests=tested,intersections_mm3=hits,passed=ok)
        rows.append(row)
        print(i,ok,min(gaps.values()),length,min(radii),hits,flush=True)
    # The trailing lead is stationary here. It clears the step even at its
    # closest point (the final station). It stays entirely behind x=0.
    right={n:fitbox(s)[3] for n,(s,_) in p.items() if ks.dynamic(n) and '_R_' in n}
    assert len(right)==4 and max(right.values())<0 and sha(FULL)==source
    result=dict(assembly=source,step_height_mm=160,lead_side='L',trailing_max_x_mm=right,
                stations=rows,passed=all(d['passed'] for d in rows),
                min_radius_mm=min(min(d['bend_radii_mm']) for d in rows),
                max_length_error_mm=max(abs(d['protected_length_mm']-350) for d in rows),
                min_step_gap_mm=min(min(d['terrain_gaps_mm'].values()) for d in rows),
                method='61 prescribed approach configurations at 1 mm spacing. Fixed final stair articulation, axle at height 215 mm, step translated in the robot frame. OCCT lead and boot intersections against the entire robot and step. Length recovered from swept volume. No claim about unsampled terrain positions, passive shaping, force balance or the earlier wheel lift.')
    write(DIR/'stair_approach.json',result)
    print('passed',result['passed'],flush=True)
if __name__=='__main__':check()
