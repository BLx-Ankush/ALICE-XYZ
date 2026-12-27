"""Solid field masks and ray intersections in the actual disk BRep."""
from precision_motion import *
X,Y,Z=V(1,0,0),V(0,1,0),V(0,0,1)
def optics(p):
    def hits(s,ignore=(),parts=p,ray=False):
        h={}
        for n,a in parts.items():
            if n in ignore or not a.BoundBox.intersect(s.BoundBox):continue
            cut=a.common(s)
            val=cut.Length if ray else abs(cut.Volume)
            if val>1e-6:h[n]=val
        return h
    def ray(o,u,d,ignore=()):
        return hits(Part.makeLine(o+u*.0001,o+u*d),ignore,ray=True)
    eyes={}
    centers=[]
    for side in 'LR':
        n='brow_rgb_'+side
        o=p[n].CenterOfGravity
        o.x=fitbox(p[n])[3]
        centers.append(o)
        r=math.tan(math.pi/6)
        h=hits(Part.makeCone(.0001*r,125*r,124.9999,o+X*.0001,X),[n,'head_visor'])
        directions=[X]+[X+r*(Y*math.cos(t)+Z*math.sin(t)) for t in np.arange(16)*np.pi/8]
        rays=[ray(o,d,125,[n,'head_visor']) for d in directions]
        eye=p['head_eye_'+side]
        glass=p['head_visor']
        volume=abs(eye.common(glass).Volume)
        # Sweep a solid shadow of the display along +X in tiled samples.
        b=fitbox(eye)
        samples=[]
        for y in np.linspace(b[1]+.1,b[4]-.1,9):
            for z in np.linspace(b[2]+.1,b[5]-.1,13):
                line=Part.makeLine(V(33,y,z),V(81,y,z))
                e=line.common(eye)
                if e.Length<1e-6:continue
                start=V(fitbox(e)[3],y,z)
                hit=ray(start,X,30)
                samples.append(dict(y=y,z=z,glass=hit.pop('head_visor',0),opaque=hit))
        eyes[side]=dict(camera_mm=list(o),opaque_cone_mm3=h,opaque_ray_mm=rays,oled_visor_overlap_mm3=volume,
            samples=len(samples),failed_samples=[s for s in samples if s['opaque'] or s['glass']==0],
            min_glass_mm=min(s['glass'] for s in samples))
        print(side,eyes[side]['opaque_cone_mm3'],len(eyes[side]['failed_samples']),flush=True)
    t=fitbox(p['head_touch_crown'])
    skins=[]
    for f in (0,.5,.98):
        for a in np.arange(16 if f else 1)*math.pi/8:
            o=V(t[3]*math.cos(a)*f,t[4]*math.sin(a)*f,t[5]+.00001)
            skins.append(Part.makeLine(o,o+5*Z).common(p['head']).Length)
    ports={}
    for tag,d in zip('FLBR',[X,Y,-X,-Y]):
        n='mic_inmp441_'+tag
        ports[n]=ray(p[n].CenterOfGravity+4*d,d,75,[n])
    for n,u in [('torso_tummy_led',X),('pelvis_charge_port',-X)]:
        o=p[n].CenterOfGravity
        ports[n]=ray(o,u,80,[n])
    for i in (-1,0,1):
        for j in range(-3+abs(i),4-abs(i)):
            ports[f'speaker_{i}_{j}']=ray(V(71.3,j*4.4,327.55+4*i),X,100,['torso_speaker'])
    print('ports',ports,'skins',min(skins),max(skins),flush=True)
    # Scan a thin planar section outside the emitter, including wheel legs.
    layer=Part.makeCylinder(370,.002,V(0,0,260.049))
    sections=hits(layer,['waist_lidar_ld19','torso_optical_band'])
    spine=p['torso_waist_aero_ribs']
    rings=[f.Surface for f in spine.Faces if isinstance(f.Surface,Part.Cylinder)]
    outer=max(rings,key=lambda c:c.Radius)
    deg=360-2*math.degrees(math.asin(outer.Radius/math.hypot(outer.Center.x,outer.Center.y)))
    print('scan',deg,sections,flush=True)
    data=dict(assembly=sha(FULL),stereo=eyes,baseline_mm=(centers[0]-centers[1]).Length,skin_mm=skins,ports_blocked_mm=ports,
        lidar=dict(z_mm=260.05,opaque_sections_mm3=sections,spine_only_clear_deg=deg),
        assumptions='Optically transmitting visor and waist band. Ray tests do not measure transmission, acoustic response or ingress rating.')
    write(DIR/'optics.json',data)
    return data

def cliff(p):
    modes=['standing_neutral','forward_arm_grasp_250g','slope_horizon_level','fold_to_carry_pod','parked_0w_kickstand','stair_step_160mm']
    checks={}
    cache={}
    for mode in modes:
        m=read(OUT/'scenes'/mode/'scene.json')
        from service_check import route_pose
        flex,radii=route_pose(p,bodies(),{n:np.array(m[n]['transform']) for n in p})
        import build_pass1b_arms as a,release_loops as rl
        pc=a.stance(mode)
        base=pc['base']
        lean=read(OUT/'pose_audit.json')[mode]['balance']['pitch_deg']-pc['body_pitch_deg']
        P,F,_,_=a.kinematics(mode)
        for side,sg in [('L',1),('R',-1)]:
            for k,s in rl.make(math.radians(base['q_hip_'+side]-lean),P,F,sg).items():
                s.translate(V(0,0,base['hip_z']-195))
                flex[k]=a.body.rot_y(s,pc['body_pitch_deg']+lean,cz=base['hip_z'])
        checks[mode]={}
        for tag in ['FL','FR','RL','RR']:
            n='cliff_tof_'+tag
            c=next(f.Surface for f in p[n].Faces if isinstance(f.Surface,Part.Cylinder))
            v=c.Axis
            o=p[n].CenterOfGravity+v*2.275
            a=V(-v.y,v.x,0);a.normalize()
            b=v.cross(a)
            def face(d):
                return Part.makePolygon([o+v*d+(a*i+b*j)*(math.tan(math.pi/8)*d) for i,j in [(1,1),(-1,1),(-1,-1),(1,-1),(1,1)]])
            cone=Part.makeLoft([face(.001),face(350)],True,True)
            T=np.linalg.inv(m[n]['transform'])
            hit={}
            for k,s in p.items():
                if n==k:continue
                rel=T if k in flex else T@m[k]['transform']
                key=n,k,mode if k in flex else tuple(rel.round(8).ravel())
                if key not in cache:
                    t=flex.get(k,s).copy()
                    t.transformShape(App.Matrix(*rel.flatten()),False)
                    cache[key]=abs(t.common(cone).Volume) if t.BoundBox.intersect(cone.BoundBox) else 0.
                if cache[key]>1e-6:hit[k]=cache[key]
            checks[mode][tag]=dict(origin=list(o),axis=list(v),blocked_mm3=hit)
            print(mode,tag,hit,flush=True)
    data=dict(assembly=sha(FULL),poses=checks,method='Solid square 45 x 45 degree frustum, 0.001 to 350 mm, body-relative pose transforms from scene manifests.',
        reference='https://www.st.com/resource/en/datasheet/vl53l5cx.pdf',passed=all(not x['blocked_mm3'] for d in checks.values() for x in d.values()))
    write(DIR/'cliff.json',data)
if __name__=='__main__':
    p=load()
    if 'cliff' in sys.argv:cliff(p)
    else:optics(p)
