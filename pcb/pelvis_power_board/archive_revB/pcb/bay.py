from frozen_board1 import *
p=get();s=p['pelvis']
for k,v in p.items():
 if any(a in k for a in ['pelvis','loom_hip','battery']):print(k,bounds(v))
for z in [201.6,202.6,203.5,204,205.4,206,210,214,219,223]:
 sec=s.common(Part.makePlane(230,150,V(-120,-75,z)))
 print(z, [(round(w.Length,2),bounds(w)[0:2]+bounds(w)[3:5]) for w in sec.Wires][:14])
for x,y in [(-50,0),(20,0),(40,20),(0,10),(0,30),(-70,0)]:
 print(x,y,sorted(round(v.Point.z,3) for v in s.common(Part.makeLine(V(x,y,140),V(x,y,230))).Vertexes))

