"""Continuous knee-plane clearance certificate for the service loop.
A sagitally symmetric hose lies on two tangent segments plus the back circle.
The occupied slab is checked by exact subtraction of the two permitted obstacle
regions. Remaining non-leg pairs are covered by the 6 + 25 posed OCCT checks.
"""
from precision_motion import *
import knee_service as ks
from service_check import BACK
def verify():
    src=TMP/'stage'/FULL.name if '--stage' in sys.argv else FULL
    p=load(src)
    frames=bodies()
    info={}
    levels=[]
    for side,sg in [('L',1),('R',-1)]:
        h,k,w=[np.array(frames[f]['origin']) for f in ('thigh_'+side,'shank_'+side,'wheel_'+side+'_body')]
        u=unit((h-k)*[1,0,1])
        k[1]=0
        center=V(*k)
        A=V(*u)
        B=V(-A.z,0,A.x)
        y=V(0,sg,0)
        def prism(x1,x2,z1,z2,y1,y2):
            points=[center+A*x+B*z+y*y1 for x,z in [(x1,z1),(x2,z1),(x2,z2),(x1,z2),(x1,z1)]]
            return Part.Face(Part.makePolygon(points)).extrude(y*(y2-y1))
        # Include plug and overbraid. Check the actual final solids.
        slab=prism(-130,130,-130,130,97.049,103.651)
        circle=Part.makeCylinder(32.001,10,center+y*95,y)
        strip=prism(-.001,146,-22.001,22.001,95,105)
        outside={}
        for link in ('thigh_'+side,'shank_'+side,'wheel_'+side+'_body'):
            for n in frames[link]['parts']:
                if ks.dynamic(n):continue
                s=p[n]
                q=s.common(slab)
                if abs(q.Volume)<1e-7:continue
                off=q.cut(circle)
                if link=='thigh_'+side and abs(off.Volume)>1e-7:off=off.cut(strip)
                outside[n]=abs(off.Volume)
        print('slab',side,outside,flush=True)
        angles={}
        for mode in ['standing_neutral','stair_step_160mm','fold_to_carry_pod','forward_arm_grasp_250g','slope_horizon_level','parked_0w_kickstand']:
            m=read(OUT/'scenes'/mode/'scene.json')
            H,K,W=[xform(np.array(m[n]['transform']),pt) for n,pt in [('pelvis',h),('thigh_'+side,k),('shank_'+side,w)]]
            phi=math.degrees(math.atan2((W-K)[2],(W-K)[0])-math.atan2((H-K)[2],(H-K)[0]))%360
            if phi<90:phi+=360
            angles[mode]=phi
            levels.append(phi)
        info[side]=dict(outside_volume_mm3=outside,angles_deg=angles)
    lo=min(levels)-.01
    hi=max(levels)+.01
    D=math.hypot(ks.T,ks.E)
    theta=math.atan2(ks.E,ks.T)
    def station(deg):
        span=math.radians(deg)-2*theta
        def length(r):return 2*math.sqrt(D*D-r*r)+r*(span-2*math.acos(r/D))
        l,h=15.,D
        assert length(l)<ks.LENGTH<length(h)
        for _ in range(56):
            r=(l+h)/2
            if length(r)>ks.LENGTH:h=r
            else:l=r
        return dict(angle_deg=deg,radius_mm=r,arc_rad=span-2*math.acos(r/D),tangent_length_mm=math.sqrt(D*D-r*r),length_mm=length(r))
    stations=[station(x) for x in np.linspace(lo,hi,161)]
    assert min(q['arc_rad'] for q in stations)>0
    r0,r1=stations[-1]['radius_mm'],stations[0]['radius_mm']
    alpha=theta-math.radians(max(0,hi-360))
    # R decreases with span since dL/dR is the positive rear arc angle.
    # y(R) = R*sin(alpha+acos(R/D)) is concave near the far end.
    # A separable lower bound over each radial subinterval avoids inferring
    # its minimum from finite samples.
    bounds=[]
    cuts=np.linspace(r0,r1,1025)
    for r,s in zip(cuts,cuts[1:]):
        bounds.append(r*min(math.sin(alpha+math.acos(r/D)),math.sin(alpha+math.acos(s/D))))
    endpoint=D*math.sin(alpha)
    transverse=min(endpoint,min(bounds))
    radial=r0-32.001
    free=min(radial,transverse-22.001)-4.5
    # Plug radius 4.5 covers connector capsules and the 3.25 mm boot.
    axial=min((97.05-96.95),(103.75-103.65))
    ok=all(all(a<1e-7 for a in b['outside_volume_mm3'].values()) for b in info.values()) and free>0 and r0>15
    result=dict(assembly=sha(src),legs=info,range_deg=[lo,hi],protected_lead_od_mm=6.,harness_mm=5.,wall_mm=.5,
        nominal_length_mm=ks.LENGTH,minimum_bend_radius_mm=r0,minimum_inside_bend_mm=r0-3,
        clearance_bound_in_slab_mm=free,clip_face_gap_mm=axial,raw_transverse_mm=transverse,
        pinch_mm3=0 if ok else None,passed=ok,stations=stations,
        method='Proved for the tangent and circular centerline family over the full stair-to-fold angle interval. Every leg obstacle entering the 97.049 to 103.651 mm slab lies in R32.001 or the forward 22.001 mm femur half-width. The tangent endpoints and backward arc bound separation from both. Boots included to R4.5. Outside bodies are checked at discrete poses. No stress, buckling or cable life inference.')
    print('continuous',ok,lo,hi,r0,free,flush=True)
    write(DIR/'loop_travel.json',result)
if __name__=='__main__':verify()
