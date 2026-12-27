"""5 mm jacketed hub lead and protective 0.5 mm radial overbraid.
World axes parallel to the standing assembly. All dimensions in millimetres.
"""
import FreeCAD as App
import Part, math
from functools import lru_cache
V=App.Vector
OD=6.
HARNESS=5.
T=113.
E=34.
YOFF=100.35
LENGTH=350.
def polar(a,r):return V(r*math.cos(a),0,r*math.sin(a))
def angle(p):return math.atan2(p.z,p.x)
def stair_route(c,start,stop,progress=1.,ordinary_exit=None):
    # A reverse bend carries the line above the 160 mm nosing.
    # Work in the frame of the final stair posture. The nosing approaches
    # from x=60 to x=0 while the exit boot turns at a fixed lead length.
    if not 0<progress<=1:raise ValueError('invalid stair roll-in fraction')
    back=c+V(-5,0,-9)*progress
    toe=V(13,c.y,149)
    r=22.
    u=(start-back).Length
    v=(stop-toe).Length
    b=angle(stop-toe)+math.acos(r/v)
    if progress<1:
        initial=ordinary_exit+math.pi
        b=b+(1-progress)*math.remainder(initial-b,2*math.pi)
        toe=stop-polar(b,r)+polar(b+math.pi/2,math.sqrt(v*v-r*r))
    d=(toe-back).Length
    def path(R):
        a=angle(start-back)+math.acos(R/u)
        t=angle(toe-back)-math.acos((R+r)/d)
        arc=(t-a)%(2*math.pi)
        turn=math.remainder(t+math.pi-b,2*math.pi)
        length=math.sqrt(u*u-R*R)+R*arc+math.sqrt(d*d-(r+R)**2)+r*turn+math.sqrt(v*v-r*r)
        return length,a,t,arc,turn
    lo,hi=32.,d-r-.0001
    if not path(lo)[0]<LENGTH<path(hi)[0]:raise ValueError('stair bend length')
    for _ in range(50):
        R=(lo+hi)*.5
        if path(R)[0]<LENGTH:lo=R
        else:hi=R
    length,a,t,arc,turn=path(R)
    split=a+(LENGTH/2-math.sqrt(u*u-R*R))/R
    assert a<split<a+arc and 0<turn<math.pi
    pa=back+polar(a,R)
    pt=back+polar(t,R)
    pb=toe+polar(b,r)
    q=toe-polar(t,r)
    mid=back+polar(split,R)
    halves=[]
    for o,p,edges in [(start,pa,[Part.Arc(pa,back+polar((a+split)/2,R),mid).toShape()]),
        (stop,pb,[Part.Arc(pb,toe+polar(b+turn/2,r),q).toShape(),Part.makeLine(q,pt),
                  Part.Arc(pt,back+polar((a+arc+split)/2,R),mid).toShape()])]:
        v=p-o
        wire=Part.Wire([Part.makeLine(o,p),*edges])
        lead=wire.makePipeShell([Part.Wire(Part.makeCircle(OD/2,o,v))],True,False)
        assert lead.isValid() and abs(wire.Length-175)<1.e-6
        halves.append((lead,o,v/v.Length,wire.Length))
    return halves,min(r,R)
def route(hip,knee,axle,sg,step_progress=None):
    c=V(knee.x,sg*YOFF,knee.z)
    U=angle(hip-knee)
    W=angle(axle-knee)
    phi=(W-U)%(2*math.pi)
    if phi<math.pi/2:phi+=2*math.pi
    d=math.hypot(T,E)
    theta=math.atan2(E,T)
    span=phi-2*theta
    def total(r):
        return 2*math.sqrt(max(0,d*d-r*r))+r*(span-2*math.acos(r/d))
    lo,hi=15.,d
    if not total(lo)<LENGTH<total(hi):raise ValueError(('out of reach',U,W,phi,total(lo),total(hi)))
    for _ in range(54):
        r=(lo+hi)/2
        if total(r)>LENGTH:hi=r
        else:lo=r
    a=U+theta
    b=a+span
    beta=math.acos(r/d)
    start=c+polar(a,d)
    stop=c+polar(b,d)
    if abs(axle.z-215)<.001 and abs(axle.x-60)<.001:
        if step_progress is None:step_progress=1.
        if step_progress!=0:return stair_route(c,start,stop,step_progress,b-beta)
    elif step_progress is not None:raise ValueError('requires final stair frame')
    mid=c+polar((a+b)/2,r)
    # Two analytic tangent half-sweeps split at the back of the loop.
    halves=[]
    for o,t,s in [(start,a+beta,1),(stop,b-beta,-1)]:
        p=c+polar(t,r)
        inner=c+polar((t+(a+b)/2)/2,r)
        v=p-o
        arc=Part.Arc(p,inner,mid).toShape()
        wire=Part.Wire([Part.makeLine(o,p),arc])
        profile=Part.Wire(Part.makeCircle(OD/2,o,v))
        lead=wire.makePipeShell([profile],True,False)
        if not lead.isValid() or len(lead.Solids)!=1:raise ValueError('sweep invalid')
        halves.append((lead,o,v/v.Length,wire.Length))
    return halves,r


@lru_cache(None)
def terminal():
    plug=Part.makeCylinder(4.5,6.6,V(0,-3.3,0),V(0,1,0))
    boot=Part.makeCone(3.25,3.15,8.,V(2.7,0,0),V(1,0,0))
    return plug.fuse(boot).cut(Part.makeCylinder(3.03,11.,V(-.04,0,0),V(1,0,0))).removeSplitter()

def fit(hip,knee,axle,sg,side,parts=None,step_progress=None):
    leads,r=route(hip,knee,axle,sg,step_progress)
    shapes={}
    for j,(lead,o,v,length) in enumerate(leads):
        prefix=('thigh_' if j==0 else 'shank_')+side
        axis=V(0,-sg if j==0 else sg,0)
        # A pivoting terminal absorbs lead rotation. The last 9 mm are
        # restrained by a tapered elastomer boot, with a 0.1 mm running fit.
        sleeve=terminal().copy()
        sleeve.Placement=App.Placement(o,App.Rotation(V(0,1,0),-math.degrees(angle(v))))
        shapes[prefix+'_collector']=sleeve
        shapes[prefix+'_wire']=lead
        if parts is not None:
            u=(hip if j==0 else axle)-knee
            u.y=0
            u.normalize()
            normal=V(-u.z,0,u.x)*(1 if j==0 else -1)
            # Flat overmolded gland seats on the link edge. Subtract the host
            # surface exactly. Keep the fork inboard face free during fold.
            base=o+axis*3.4
            thickness=4.5 if j else 1.3
            def disc(x):return Part.makeCylinder(5.4,thickness,base-normal*x,axis)
            pts=[base+u*a-normal*b for a,b in [(-5.4,0),(5.4,0),(5.4,15),(-5.4,15),(-5.4,0)]]
            pad=Part.Face(Part.makePolygon(pts)).extrude(axis*thickness)
            pad=pad.fuse(disc(0)).fuse(disc(15)).removeSplitter().cut(parts[prefix])
            solids=sorted(pad.Solids,key=lambda a:a.Volume,reverse=True)
            shapes[prefix+'_clip']=solids[0]
    for n,s in shapes.items():
        if not s.isValid() or len(s.Solids)!=1:raise ValueError((n,len(s.Solids)))
    return shapes,r


def neutral(p):
    # Fill the earlier slip-ring socket to a continuous M4 shank and head.
    for side,sg in [('L',1),('R',-1)]:
        axis=V(0,sg,0)
        k='knee_pitch_'+side
        pin=p[k+'_linkage_pin']
        center=next(f.Surface.Center for f in pin.Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-2)<1e-5)
        knee=V(center.x,0,center.z)
        shaft=Part.makeCylinder(2.,9.15,knee+axis*99.85,axis)
        cap=Part.makeCylinder(5.,2.45,knee+axis*106.55,axis)
        p[k+'_linkage_pin']=shaft.fuse(cap).removeSplitter()
        shapes,r=fit(V(0,0,195),knee,V(0,0,55),sg,side,p)
        p.update(shapes)
    return p

def dynamic(n):
    return n.startswith(('shank_','thigh_')) and n.endswith(('_wire','_collector'))

