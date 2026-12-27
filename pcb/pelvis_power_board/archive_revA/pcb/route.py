from design import *
from pathlib import Path
import json,ctypes as c,collections,random,math
Tpath=Path(__file__).resolve().parents[1]/'.cache/board1'
pads=json.loads((Tpath/'pads.json').read_text())
maze=c.CDLL(str(Tpath/'maze.dll'))
maze.paint.argtypes=[c.c_double]*5+[c.c_int]*4
out=(c.c_int*20000)()
W=681;P=W*481
def point(x,y,z=0):return round(x*8)+W*round(y*8)+P*z
def xyz(i):return i%W/8,(i%P//W)/8,i//P
ns=collections.defaultdict(list)
tracks=[];vias=[];ids={};trees=collections.defaultdict(set)
def ID(n):return ids.setdefault(n,len(ids)+1) if n else -1
def via(n,x,y):
    vias.append([n,x,y])
    maze.paint(x,y,x,y,.275,2,ID(n),1,0)
    trees[n].update([point(x,y),point(x,y,1)])
def track(n,w,z,*verts):
    for (x,y),(X,Y) in zip(verts,verts[1:]):
        if (x,y)==(X,Y):continue
        tracks.append([n,w,z,x,y,X,Y])
        maze.paint(x,y,X,Y,w/2,z,ID(n),0,0)
        m=math.ceil(8*math.hypot(x-X,y-Y))
        trees[n].update(point(x+(X-x)*i/m,y+(Y-y)*i/m,z) for i in range(m+1))
def setup():
    maze.reset();tracks.clear();vias.clear();ns.clear();trees.clear()
    for k in pads:
        x,y,w,h,n,dr=[k[a] for a in ('x','y','w','h','n','hole')]
        if n:ns[n].append(k)
        if k['round']:maze.paint(x,y,x,y,w/2,2 if dr else 0,ID(n),1 if n else 2,1)
        else:maze.paint(x-w/2,y-h/2,x+w/2,y+h/2,0,2 if dr else 0,ID(n),1 if dr else 0,2)
    for x in (0,85):
        for y in (0,60):maze.paint(x,y,x,y,3.25,2,-1,2,1)
    track('PACK',3.6,0,(16,4.72),(21.5,4.72),(22.31,5.53))
    track('PACK',1.15,0,(16,4.72),(16,8.15),(14.85,9.3),(5.5,9.3),(4,11),(4,12.8))
    track('FUSED',3.8,0,(29.09,5.6),(32.5,5.6),(33.9,4.2),(35,4.2))
    track('FUSED',1.3,0,(35,4.2),(40.74,4.2))
    track('SAFE',2.3,0,(40.74,1.92),(42.5,1.92),(44.04,3.46),(44.04,4.1))
    track(M,3.1,0,(49.96,4.1),(52.4,4.1),(54.3,2.2),(74.6,2.2))
    track(M,2.6,0,(53.54,3.6),(53.54,13.1))
    track(M,2.5,0,(65.95,2.2),(65.95,7))
    track(M,2.3,0,(74.6,2.2),(76.8,2.2),(78.6,4),(78.6,6.1),(80.1,7.6),(81.78,7.6))
    track(M,2.5,0,(81.78,7.6),(79.2,7.6),(76.85,9.95),(76.85,50.55),(78.7,52.4),(81,52.4))
    track(S,2.65,0,(59.46,6.8),(60.6,6.8),(63.8,10),(68.5,10),(71.4,12.9),(71.4,52.8),(72.6,54))
    for y in [21.5,32.5,43.5]:track(S,2.3,0,(71.4,y),(73.86,y))
    for x in [51.1,52.1]:
        for y in [4.3,5.3,6.3]:via(M,x,y)
    track(M,2.55,0,(51.6,4.1),(51.6,6.3),(53.54,6.3))
    track(M,2.2,1,(51.6,4.3),(51.6,6.8),(49.8,8.6),(19.32,8.6),(18.52,9.4),(15.6,9.4),(14,11),(14,12.8))
    track('DUMP_LOW',2.25,0,(17,13.1),(24.74,13.1))
    track('DUMP_LOW',1.1,0,(24.74,12.9),(31.04,12.9))
    track(G,1.5,0,(31.04,10.62),(29.1,10.62))
    for x in [28.9,29.85,30.8]:via(G,x,10.55)
    track(G,1.1,0,(28.9,10.55),(30.8,10.55),(30.8,10.62))
    track(M,2.2,1,(14,12.8),(10.4,12.8),(7.3,15.9),(7.3,19.25),(8.75,20.7),(11.25,20.7),(14.45,23.9))
    for x in [12.2,13.1,14]:
        for y in [22.9,23.8]:via(M,x,y)
    for z in [0,1]:track(M,2.3,z,(12.2,23.5),(14.45,23.5))
    track(T,2.3,0,(8.54,24.35),(8.19,24),(3.2,24))
    track(M,.74,0,(14.45,24.35),(15.48,25.38),(15.48,31.8),(14.7,32.58),(14.7,33.75))
    for x in [32,33]:via(V,x,40.5)
    track(V,1,0,(31.75,38),(31.75,40.5),(33,40.5))
    track(V,1,1,(33,40.5),(10,40.5),(8,42.5),(8,50.9),(5.4,53.5))
    track(V,.85,1,(18.09,40.5),(18.09,20.5))
def register(k):
    for z in range(1+int(k['hole']>0)):trees[k['n']].add(point(k['x'],k['y'],z))
def route(n):
    maze.clear()
    left=ns[n][:]
    
    def near(k):
        x,y=k['x'],k['y']
        return min((x-X)**2+(y-Y)**2 for X,Y in roots)
    roots=[(k['x'],k['y']) for k in left if point(k['x'],k['y']) in trees[n] or (k['hole'] and point(k['x'],k['y'],1) in trees[n])]
    dedicated=n==G and len(left)<=8
    if dedicated:
        register(left[0]);register(left[-1]);left=left[1:-1]
    if n==G and len(left)>8:
        for k in left[:]:
            if k['hole']:register(k);left.remove(k)
    if not roots and n!=G:
        k=left.pop(0);register(k);roots.append((k['x'],k['y']))
    for a in trees[n]:maze.target(a)
    bad=[]
    while left:
        k=min(left,key=near) if roots else left[0];left.remove(k)
        start=point(k['x'],k['y'])
        count=maze.route(ID(n),start,int(k['hole']>0),int(n==G and not dedicated),out)
        if not count:bad.append(k['r']+'.'+k['pin']);continue
        path=out[:count]
        roots.append((k['x'],k['y']))
        register(k);maze.target(start)
        if k['hole']:maze.target(start+P)
        for a in path:maze.target(a)
        a=0
        for i in range(1,len(path)):
            if i+1<len(path) and path[i+1]-path[i]==path[i]-path[i-1]:continue
            x,y,z=xyz(path[a]);X,Y,Z=xyz(path[i])
            if z!=Z:via(n,x,y)
            else:track(n,.18,z,(x,y),(X,Y))
            a=i
    return bad
if __name__=='__main__':
    setup()
    order=[n for n in ns if not n.startswith('unconnected')]
    first=['BST','SW','VIN_ISO','SAFE',M,S,T,'PACK','VREF','TRIP','CAN_H','CAN_L','SCK','MOSI','MISO',G,V,A]
    order=first+sorted(set(order)-set(first),key=lambda n:(-len(ns[n]),n))
    best=999
    for iteration in range(12):
        if iteration:setup()
        gg=ns[G];ns[G]=[k for ref,pin in [('J15','22'),('U1','1'),('U1','2'),('J10','2'),('J10','8'),('J16','1')] for k in gg if k['r']==ref and k['pin']==pin]
        route(G)
        ns[G]=gg
        bad={n:b for n in order if (b:=route(n))}
        print(iteration,len(tracks),len(vias),bad,flush=True)
        if not bad:
            maze.clear()
            for x in range(2,85,4):
                for y in range(2,59,4):
                    for dx,dy in [(0,0),(1,1),(-1,1),(1,-1),(-1,-1)]:
                        if (x+dx,y+dy)==(35,25):continue
                        a=point(x+dx,y+dy)
                        if maze.route(ID(G),a,0,1,out)==2 and out[0]==a+P:
                            via(G,x+dx,y+dy);break
        if len(bad)<best:
            best=len(bad);(Tpath/'routes.json').write_text(json.dumps([tracks,vias]))
        if not bad:break
        for n in bad:order.remove(n);order.insert(7,n)
