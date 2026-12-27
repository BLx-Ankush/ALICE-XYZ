"""Constant-length alternative hose envelope. Not a released routing or printable part."""
from precision_loop import *
def geometry(h,k,w,sign):
    A=h.copy()
    B=w.copy()
    A[1]=sign*109
    B[1]=sign*99
    a0=math.atan2((h-k)[2],(h-k)[0])
    b0=math.atan2((w-k)[2],(w-k)[0])
    span=(b0-a0)%(2*math.pi)
    ts=np.linspace(0,1,241)
    def curve(r):
        alpha=math.acos(r/115)
        angles=a0+alpha+ts*(span-2*alpha)
        x=k[0]+r*np.cos(angles)
        z=k[2]+r*np.sin(angles)
        y=sign*(109-10*(ts**3*(10-15*ts+6*ts**2)))
        return np.array([x,y,z]).T
    def length(r):return 2*math.sqrt(115**2-r*r)+sum(np.linalg.norm(np.diff(curve(r),axis=0),axis=1))
    lo,hi=25.,88.
    for _ in range(30):
        mid=(lo+hi)/2
        if length(mid)>368:hi=mid
        else:lo=mid
    if abs(length(mid)-368)>.001:return None
    points=curve(mid)
    section=Part.BSplineCurve()
    section.interpolate([V(*x) for x in points[::6]],InitialTangent=V(*unit(points[0]-A)),FinalTangent=V(*unit(B-points[-1])),Scale=False)
    edge=section.toShape()
    wire=Part.Wire([Part.makeLine(V(*A),V(*points[0])),edge,Part.makeLine(V(*points[-1]),V(*B))])
    radius=1/max(edge.curvatureAt(t) for t in np.linspace(edge.FirstParameter,edge.LastParameter,81))
    return wire,mid,radius
def verify():
    p=load()
    frames=bodies()
    data={}
    for s,sg in [('L',1),('R',-1)]:
        h,k,w=[frames[f]['origin'] for f in ('thigh_'+s,'shank_'+s,'wheel_'+s+'_body')]
        checks=[]
        data[s]=checks
        for i,q in enumerate([{}]+[x[0] for x in draw()]):
            H=around(h,np.array([0,1,0]),q.get('hip_pitch_'+s,0))
            K=H@around(k,np.array([0,1,0]),q.get('knee_pitch_'+s,0))
            trial=geometry(h,xform(H,k),xform(K,w),sg)
            if trial is None:
                checks.append(dict(pose=i-1,error='span outside trial range'))
                continue
            wire,r,rmin=trial
            obs={}
            for link,T in [('pelvis',np.eye(4)),('thigh_'+s,H),('shank_'+s,K),('wheel_'+s+'_body',K)]:
                for n in frames[link]['parts']:
                    obj=p[n].copy()
                    obj.transformShape(App.Matrix(*T.ravel()),False)
                    if lower(box(obj),box(wire))>3.6:continue
                    d=wire.distToShape(obj)[0]
                    if d<3.5:obs[n]=d
            print(s,i,r,rmin,wire.Length,obs,flush=True)
            checks.append(dict(pose=i-1,length_mm=wire.Length,radius_mm=r,min_bend_mm=rmin,violations_mm=obs))
            write(DIR/'flex_routed.json',dict(assembly=sha(FULL),bore_mm=5,wall_mm=1,design_length_mm=368,
                scope='Unanchored centerline trial around knee only. Minimum 3.5 mm from solid to centerline. Drive and terminal fittings, clips, full travel, ToF, ground and slack control remain unqualified.',sides=data))
            if obs and i==0:break
if __name__=='__main__':verify()
