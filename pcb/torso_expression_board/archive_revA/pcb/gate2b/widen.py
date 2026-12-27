"""Widen auxiliary rail segments against occupied pads, tracks, and through holes before refilling both ground planes."""
from context2 import *
import json,math
from shapely.geometry import Point,LineString,box
tr,vs=json.loads((T/'routes.json').read_text())
pads=json.loads((T/'pads.json').read_text())
shapes=[]
for pad in pads:
    x,y,w,h,n,dr=[pad[a] for a in ('x','y','w','h','n','hole')]
    shapes.append((n,2 if dr else pad['layer'],box(x-w/2,y-h/2,x+w/2,y+h/2),.215 if dr else .17))
for n,x,y in vs:shapes.append((n,2,Point(x,y),.449))
for n,w,z,x,y,X,Y in tr:
    shapes.append((n,z,LineString([(x,y),(X,Y)]),w/2+.17))
import shapely
tree=shapely.STRtree([a[2] for a in shapes])
widths={'+11V6_SERVO_UPPER':1.1,'+12V_TRUNK':1.2,'+6V0_MICRO_SERVO':1.,'+5V_TORSO':.8,'VIN_ISO':.85,'+3V3_TORSO':.5,'SPK_P':.35,'SPK_N':.35,'+6V0_ANT':.7,'+3V3_HEAD':.45,'SW5':.6,'SW6':.6}
for i,t in enumerate(tr):
    n,w,z,x,y,X,Y=t
    if n not in widths or w>=widths[n]:continue
    line=LineString([(x,y),(X,Y)])
    bound=min(widths[n]/2,x-.43,y-.43,X-.43,Y-.43,Wmm-.43-max(x,X),Hmm-.43-max(y,Y))
    for j in tree.query(line.buffer(1.7)):
        m,l,q,r=shapes[j]
        if n!=m and l in (z,2):bound=min(bound,line.distance(q)-r)
    t[1]=max(w,math.floor(100*bound)*.02)
    shapes[len(shapes)-len(tr)+i]=(n,z,line,t[1]/2+.17)
(T/'wide.json').write_text(json.dumps([tr,vs]))
