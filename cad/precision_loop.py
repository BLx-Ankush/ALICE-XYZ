"""Packaging trial only. Tangential hose loop outside knee with a 5 mm ID and a 1 mm wall."""
from precision_motion import *
def path(h,k,w,sign,R=54):
    # Use the two tangencies of a swept envelope in the pitch plane.
    def arg(x):return math.atan2(x[2],x[0])
    a=arg(h-k)+math.acos(R/np.linalg.norm((h-k)[[0,2]]))
    b=arg(w-k)-math.acos(R/np.linalg.norm((w-k)[[0,2]]))
    while b<a:b+=2*math.pi
    def circ(t):return k+R*np.array([math.cos(t),0,math.sin(t)])
    q0,q1=circ(a),circ(b)
    A=h.copy()
    B=w.copy()
    A[1]=sign*108
    B[1]=sign*99
    q0[1]=q1[1]=sign*104
    mid=circ((a+b)/2)
    mid[1]=sign*104
    # Two straight legs run to the drive entry planes. The circular section
    # is a constant-radius envelope, not a length-compensated hose model.
    segments=[Part.makeCylinder(3.5,np.linalg.norm(x-y),V(*x),V(*(y-x))) for x,y in [(A,q0),(q1,B)]]
    curve=Part.Arc(V(*q0),V(*mid),V(*q1)).toShape()
    profile=Part.Wire(Part.makeCircle(3.5,V(*q0),curve.tangentAt(curve.FirstParameter)))
    segments.append(Part.Wire([curve]).makePipeShell([profile],True,False))
    return segments,np.linalg.norm(A-q0)+np.linalg.norm(q1-B)+curve.Length
def trial():
    p=load()
    frames=bodies()
    data={}
    for s,sg in [('L',1),('R',-1)]:
        h,k,w=[frames[f]['origin'] for f in ('thigh_'+s,'shank_'+s,'wheel_'+s+'_body')]
        checks=[]
        for i,q in enumerate([{}]+[x[0] for x in draw()]):
            H=around(h,np.array([0,1,0]),q.get('hip_pitch_'+s,0))
            K=H@around(k,np.array([0,1,0]),q.get('knee_pitch_'+s,0))
            probes,length=path(h,xform(H,k),xform(K,w),sg)
            hits={}
            for link,T in [('pelvis',np.eye(4)),('thigh_'+s,H),('shank_'+s,K),('wheel_'+s+'_body',K)]:
                for n in frames[link]['parts']:
                    obj=p[n].copy()
                    obj.transformShape(App.Matrix(*T.ravel()),False)
                    for j,b in enumerate(probes):
                        if not b.BoundBox.intersect(obj.BoundBox):continue
                        v=abs(b.common(obj).Volume)
                        if v>.001:hits[n+'_'+str(j)]=v
            print(s,i,length,hits,flush=True)
            checks.append(dict(pose=i-1,length_mm=length,hits_mm3=hits))
        data[s]=checks
        write(DIR/'external_loop_trial.json',dict(assembly=sha(FULL),bore_mm=5,wall_mm=1,bend_radius_mm=54,
            scope='Envelope from hip to wheel. Leg and pelvis obstacles. Excludes fittings and slack storage. No geometry committed.',sides=data))
if __name__=='__main__':trial()
