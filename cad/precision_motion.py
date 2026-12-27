"""Disk-driven forward transforms plus geometric closure of all six parallel rods."""
from audit_gate1_zero_gap_freeze import *
import xml.etree.ElementTree as ET

def unit(a):return a/np.linalg.norm(a)
def rot(u,t):
    x,y,z=unit(u)
    k=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(t)*k+(1-math.cos(t))*(k@k)
def matrix(R=np.eye(3),t=np.zeros(3)):
    m=np.eye(4)
    m[:3,:3]=R
    m[:3,3]=t
    return m
def around(c,u,t):
    R=rot(u,t)
    return matrix(R,c-R@c)
def vec(a,k):
    return np.fromstring(a.get(k,'0 0 0'),sep=' ')
def xform(m,p):return m[:3,:3]@p+m[:3,3]
def cyl(s,r):
    return [f.Surface for f in s.Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-r)<.00001]
def ball(s,r):
    return [np.array(f.Surface.Center) for f in s.Faces if isinstance(f.Surface,Part.Sphere) and abs(f.Surface.Radius-r)<.00001]
def closest_axis(s,r,p):
    c=min(cyl(s,r),key=lambda c:np.linalg.norm(np.array(c.Center)-p))
    return np.array(c.Axis)
def acute(a,b):
    return math.degrees(math.acos(min(1.,abs(unit(a)@unit(b)))))
def bodies():
    model=ET.parse(ROOT/'rl_training/alice_23dof.xml')
    frames={}
    def walk(b,parent,org):
        pivot=org+vec(b,'pos')*1000
        n=b.get('name')
        frames[n]=dict(origin=pivot,parent=parent,joint=b.find('joint'),
            parts=[g.get('name') for g in b.findall('geom') if g.get('mesh')])
        for sub in b.findall('body'):walk(sub,n,pivot)
    walk(model.find('worldbody/body'),None,np.zeros(3))
    return frames

def draw(seed=63023):
    rng=np.random.default_rng(seed)
    for i in range(25):
        f=(i+rng.random())/25
        # Smooth crouch plus a differential leg command and a simultaneous
        # forward reach. Stagger both sides and add independent grip motion.
        q={}
        for side,d in [('L',1),('R',-1)]:
            bend=.98*f+d*rng.uniform(-.17,.17)
            q['hip_pitch_'+side]=bend/2+rng.uniform(-.1,.1)
            q['knee_pitch_'+side]=-bend
            q['wheel_'+side]=rng.uniform(-math.pi,math.pi)
            reach=rng.uniform(.03,1.)
            q['shoulder_pitch_'+side]=2.37*reach
            q['shoulder_roll_'+side]=rng.uniform(-.24,.12)
            q['elbow_pitch_'+side]=1.65*reach+rng.uniform(-.1,.1)
            q['gripper_'+side]=q['gripper_'+side+'__opposed']=rng.uniform(0,.025)
            q['antenna_'+side]=rng.uniform(-.21,.79)
        q['kickstand_pitch']=rng.uniform(-1.7,-.01)
        yield q,rng.uniform([-2,-2,-10,-6,-6,-8],[2,2,5,6,6,8])

def rod_basis(direction,a,b):
    v=unit(direction)
    w=unit(a+b)
    x=unit(w-v*(w@v))
    return np.column_stack((v,x,np.cross(v,x)))

def pose(p,frames,q,head):
    import build_pass1b_head as fabrication
    xx,yy,zz=np.eye(3)
    A=head[3:]*math.pi/180
    R=rot(zz,A[2])@rot(yy,A[1])@rot(xx,A[0])
    origin=frames['head_plate']['origin']
    platform=matrix(R,origin+head[:3]-R@origin)
    transforms={'head_plate':platform}
    swing={}
    for i in range(1,7):
        name='stewart_'+str(i)
        crank=frames[name+'_crank']
        u=vec(crank['joint'],'axis')
        s=crank['origin']
        base=ball(p[name+'_ball_base'],2.5)[0]
        tip=ball(p[name+'_ball_head'],2.5)[0]
        moved=xform(platform,tip)
        center=s+u*(u@(base-s))
        v=base-center
        t=moved-center
        a=t@v
        b=t@np.cross(u,v)
        c=(v@v+t@t-(tip-base)@(tip-base))/2
        angle=math.atan2(b,a)
        angle=min([math.remainder(angle+d*math.acos(c/math.hypot(a,b)),2*math.pi) for d in [-1,1]],key=abs)
        q[name]=angle
        C=around(s,u,angle)
        transforms[name+'_crank']=C
        new=xform(C,base)
        low=closest_axis(p[name+'_ball_base'],1.25,base)
        high=closest_axis(p[name+'_ball_head'],1.25,tip)
        if low@high<0:high=-high
        lo=C[:3,:3]@low
        hi=R@high
        T=rod_basis(moved-new,lo,hi)@rod_basis(tip-base,low,high).T
        transforms[name+'_rod']=matrix(T,new-T@base)
        rod=p[name+'_tie_rod']
        for j,pt,target,axis in [('base',base,new,lo),('head',tip,moved,hi)]:
            socket=min(ball(rod,2.65),key=lambda a:np.linalg.norm(a-pt))
            swing[name+'_'+j]=[acute(T@closest_axis(rod,3.6,pt),axis),np.linalg.norm(T@(socket-base)+new-target)]
    placements={}
    for n,b in frames.items():
        if n not in transforms:
            prev=transforms[b['parent']] if b['parent'] else np.eye(4)
            j=b['joint']
            D=np.eye(4)
            if j is not None:
                t=q[j.get('name')]
                axis=vec(j,'axis')
                D=matrix(t=t*1000*axis) if j.get('type')=='slide' else around(b['origin'],axis,t)
            transforms[n]=prev@D
        for k in b['parts']:placements[k]=transforms[n]
    for side,sign in [('L',1),('R',-1)]:
        key='gripper_'+side+'_coupler'
        c=cyl(p[key],1.65)[0]
        placements[key]=placements[key]@around(np.array(c.Center),np.array(c.Axis),sign*100*q['gripper_'+side])
        # Fixed clevis and M2 axle. The stalk rotates about the tilted pin.
        for suffix in ['_horn','_linkage_pin']: placements['antenna_'+side+suffix]=platform
    cable=fabrication.cable_path({'R':R,'t':head[:3]+[0,0,164]})
    profile=Part.Wire(Part.makeCircle(3.75,cable.Vertexes[0].Point,V(0,0,1)))
    tube=cable.makePipeShell([profile],True,False)
    tube.translate(V(*frames['torso']['origin']))
    if not tube.isValid():raise ValueError('Invalid flexible cable')
    return placements,tube,swing

def fitbox(s):
    b=s.optimalBoundingBox()
    return np.array([b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax])
def broadphase(boxes,T):
    center=boxes[:,:3]*.5+boxes[:,3:]*.5
    half=(boxes[:,3:]-boxes[:,:3])*.5+1e-5
    rot=T[:,:3,:3]
    c=np.einsum('nij,nj->ni',rot,center)+T[:,:3,3]
    h=np.einsum('nij,nj->ni',abs(rot),half)
    a,b=np.where(np.triu((abs(c[:,None]-c)<=h[:,None]+h).all(2),1))
    # Reject only on a separating plane of the two transformed OBBs.
    ok=np.ones(len(a),bool)
    for i,j in [(a,b),(b,a)]:
        rt=rot[i].transpose(0,2,1)
        ok&=(abs(np.einsum('nij,nj->ni',rt,c[i]-c[j]))<=half[i]+np.einsum('nij,nj->ni',abs(rt@rot[j]),half[j])).all(1)
    return zip(a[ok],b[ok])

def sweep(p,limit=25,source=FULL):
    from release_capture import capture,involved
    revision=sha(source)
    frames=bodies()
    names=list(p)
    boxes=np.array([fitbox(p[k]) for k in names])
    cache={}
    result=[]
    cable=names.index('stewart_umbilical')
    for idx,(q,h) in enumerate(draw()):
        if idx>=limit:break
        print('motion',idx,flush=True)
        try:
            tr,tube,swing=pose(p,frames,q,h)
        except Exception as e:
            import traceback
            traceback.print_exc()
            result.append(dict(index=idx,passed=False,error=repr(e),command=q,head=h.tolist()))
            continue
        T=np.array([tr[k] for k in names])
        boxes[cable]=fitbox(tube)
        moved={cable:tube}
        from service_check import route_pose
        overlay,bends=route_pose(p,frames,tr)
        import release_loops as rl
        overlay.update(rl.get_angles(tr))
        for n,v in overlay.items():
            i=names.index(n)
            T[i]=np.eye(4)
            boxes[i]=fitbox(v)
            moved[i]=v
        flexible=set(moved)
        def shape(i):
            if i not in moved:
                m=p[names[i]].copy()
                m.transformShape(App.Matrix(*T[i].flatten()),False)
                moved[i]=m
            return moved[i]
        checks=0
        reused=0
        peak=0
        collisions=[]
        cable_tests=[]
        for i,j in broadphase(boxes,T):
            rel=np.linalg.inv(T[i])@T[j]
            key=(i,j,tuple(rel.round(9).ravel()))
            if not flexible.intersection((i,j)) and key in cache:
                vol=cache[key]
                reused+=1
            else:
                common=shape(i).common(shape(j))
                vol=abs(common.Volume) if not common.isNull() else 0.
                checks+=1
                if not flexible.intersection((i,j)):cache[key]=vol
            if involved(names[i]) or involved(names[j]):cable_tests.append([names[i],names[j],vol])
            if not math.isfinite(vol) or vol>(0. if rl.isloom(names[i]) or rl.isloom(names[j]) else .001):
                print('collision',idx,names[i],names[j],vol,flush=True)
                collisions.append([names[i],names[j],vol])
            peak=max(peak,vol)
        limits=[]
        for b in frames.values():
            j=b['joint']
            if j is None or j.get('name') not in q or not j.get('range'):continue
            lo,hi=vec(j,'range')
            if not lo<=q[j.get('name')]<=hi:limits.append(j.get('name'))
        angle=max(x[0] for x in swing.values())
        err=max(x[1] for x in swing.values())
        service=capture(idx,lambda n:shape(names.index(n)),cable_tests)
        result.append(dict(index=idx,command=q,head_mm_deg=h.tolist(),swivels_deg_error_mm=swing,service=service,
            max_angle_deg=angle,max_error_mm=err,checked=checks,reused=reused,limits=limits,
            max_overlap_mm3=peak,collisions=collisions,passed=service['passed'] and not collisions and not limits and angle<=26 and err<=.02))
        print('sample',idx,checks,reused,peak,angle,err,limits,flush=True)
        write(DIR/'sweep.json',dict(assembly=revision,seed=63023,poses=result,passed=len(result)==25 and all(r['passed'] for r in result)))
if __name__=='__main__':
    path=TMP/'stage'/FULL.name if '--stage' in sys.argv else FULL
    sweep(load(path),source=path)

