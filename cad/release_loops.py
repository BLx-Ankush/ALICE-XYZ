"""Fixed-length jacketed leads. Dimensions in millimetres, in the torso reference frame."""
import FreeCAD as App
import Part,math,numpy as np
V=App.Vector
Y=V(0,1,0)
Z=V(0,0,1)
def norm(v):return v/v.Length
def bend(points,r,od,measure=False):
    # Intersect straight tangents with the exact circular fillet in each
    # local osculating plane. No smoothing approximation in the BRep.
    last=points[0]
    segments=[]
    length=0
    for a,b,c in zip(points,points[1:],points[2:]):
        u,v=norm(b-a),norm(c-b)
        angle=math.acos(max(-1.,min(1.,u.dot(v))))
        setback=r*math.tan(angle/2)
        p,q=b-u*setback,b+v*setback
        run=(p-last).dot(u)
        if run<.002:raise ValueError(('short tangent',run,a,b,c))
        length+=run+r*angle
        if not measure:
            mid=b+norm(v-u)*(r/math.cos(angle/2)-r)
            segments.extend([Part.makeLine(last,p),Part.Arc(p,mid,q).toShape()])
        last=q
    run=(points[-1]-last).dot(v)
    if run<.002:raise ValueError(('last tangent',run))
    length+=run
    if measure:return length
    segments.append(Part.makeLine(last,points[-1]))
    path=Part.Wire(segments)
    profile=Part.Wire(Part.makeCircle(od/2,points[0],points[1]-points[0]))
    s=path.makePipeShell([profile],True,False)
    if len(s.Solids)!=1 or not s.isValid() or abs(s.Volume/(math.pi*(od/2)**2)-length)>.0001:raise ValueError('jacket sweep')
    return s
def hip(q):
    x,z=-40*math.sin(q),-40*math.cos(q)
    depth=(122+x-z)/2
    return [V(18.75,11,211.4),V(38,11,211.4),V(38,44.5,211.4),V(38,44.5,195-depth),
            V(x,44.5,195-depth),V(x,44.5,195+z),V(x,96.35,195+z)]
def arm(P,F):
    O=V(4,129,319.05)
    def apply(A,v):return V(*(A@np.array(v)))
    E=O+apply(P,V(142,0,0))
    G=E+apply(F,V(47,0,0))
    def points(d):
        return [V(39,24,277),V(39,24,295),V(39,129+d,295),
                O+Y*d+Z*16,E+apply(P,Y*d),G+apply(F,Y*d),G+apply(F,Y*6)]
    lo,hi=39.,97.
    for i in range(36):
        d=(lo+hi)/2
        if bend(points(d),12.3,4.4,True)>438:hi=d
        else:lo=d
    pts=points(d)
    if abs(bend(pts,12.3,4.4,True)-438)>.00001:raise ValueError(('arm reach',d,bend(pts,12.3,4.4,True)))
    return pts
def port(sh,start,axis,length,r,lead=1.):
    axis=norm(axis)
    # Wide end of the lead-in is at the exterior.
    tool=Part.makeCylinder(r,length,start,axis)
    cone=Part.makeCone(r+lead,r,lead,start,axis)
    return sh.cut(tool.fuse(cone)).removeSplitter()
def forearm(sh):
    return port(sh,V(47,19.6,0),-Y,9,2.48,2.)
def openings(p):
    # Relief inside the hip saddle. Keep the central radial attachment
    # untouched. A crescent exit accommodates the changing lead angle.
    for sg in [1,-1]:
        y=Y*sg
        def box(x,X,a,b,z,Z):return Part.makeBox(X-x,b-a,Z-z,V(x,a if sg>0 else -b,z))
        pod=p['pelvis']
        pod=pod.cut(bend([V(v.x,sg*v.y,v.z) for v in hip(math.pi/2)[:3]+[V(38,44.5,181)]],15.25,6.65))
        pod=pod.cut(box(33.4,42.6,39.9,49.1,150,182))
        pod=port(pod,V(38,44.5*sg,182),Z,9,3.325,1.25)
        inner=Part.makeCylinder(35.9,60,V(0,39*sg,195),y)
        arch=box(-45,34.7,41,48,150,201).cut(inner)
        pod=pod.cut(arch)
        exit=box(-45,-5,41,93,150,201).cut(inner)
        pod=pod.cut(exit)
        p['pelvis']=pod.removeSplitter()
        p['torso']=port(p['torso'],V(39,sg*89.5,295),-y,52,2.5,3.1)
    return p
def make(q,P,F,sg):
    pts=hip(q)
    armpts=arm(P,F)
    def signed(s):
        if sg<0:return s.mirror(V(),Y)
        return s
    side='L' if sg==1 else 'R'
    def protected(pts,r,od,offset):
        axis=norm(pts[-2]-pts[-1])
        shell=bend(pts,r,od)
        boot=Part.makeCone(od/2+.95,od/2+.1,8,pts[-1]+axis*offset,axis)
        sleeve=shell.fuse(boot).removeSplitter()
        assert sleeve.isValid() and len(sleeve.Solids)==1
        return signed(sleeve)
    return {'loom_hip_'+side:protected(pts,15.25,6.,3.),
            'loom_arm_'+side:protected(armpts,12.3,4.4,14.)}
def isloom(name):return name.startswith('loom_')
def get_angles(T):
    import stewart_ik as ik
    result={}
    for side,sg in [('L',1),('R',-1)]:
        def mirror(t):
            c=np.diag([1,sg,1])
            return c@t@c
        base=T['pelvis']
        def rot(n):return mirror(base[:3,:3].T@T[n+'_'+side][:3,:3])
        A=rot('thigh')
        q=math.radians(52.5047502354413)+math.atan2(A[0,2],A[0,0])
        P=rot('upper_arm')@ik.rpy_matrix(0,-136,0)
        F=rot('forearm')@ik.rpy_matrix(0,129,0)
        for name,s in make(q,P,F,sg).items():
            s.transformShape(App.Matrix(*base.ravel()),False)
            result[name]=s
    return result
