from context2 import *
from board import *
from pathlib import Path
import json,ctypes as c,collections,random,math
Tpath=T
pads=json.loads((Tpath/'pads.json').read_text())
maze=c.CDLL(str(Tpath/'maze.dll'))
maze.paint.argtypes=[c.c_double]*5+[c.c_int]*4
out=(c.c_int*20000)()
W=Wmm*8+1;P=W*(Hmm*8+1)
def point(x,y,z=0):return round(x*8)+W*round(y*8)+P*z
def xyz(i):return i%W/8,(i%P//W)/8,i//P
ns=collections.defaultdict(list)
tracks=[];vias=[];ids={};trees=collections.defaultdict(set)
def ID(n):return ids.setdefault(n,len(ids)+1) if n else -1
def via(n,x,y):
    vias.append([n,x,y])
    if live:maze.reserve(point(x,y));return
    maze.paint(x,y,x,y,.275,2,ID(n),1,0)
    trees[n].update([point(x,y),point(x,y,1)])
def track(n,w,z,*verts):
    for (x,y),(X,Y) in zip(verts,verts[1:]):
        if (x,y)==(X,Y):continue
        tracks.append([n,w,z,x,y,X,Y])
        if live:continue
        maze.paint(x,y,X,Y,w/2,z,ID(n),0,0)
        m=math.ceil(8*math.hypot(x-X,y-Y))
        trees[n].update(point(x+(X-x)*i/m,y+(Y-y)*i/m,z) for i in range(m+1))
live=False
def setup():
    maze.reset();tracks.clear();vias.clear();ns.clear();trees.clear()
    for k in pads:
        x,y,w,h,n,dr=[k[a] for a in ('x','y','w','h','n','hole')]
        if n:ns[n].append(k)
        if k['round']:maze.paint(x,y,x,y,w/2,2 if dr else k['layer'],ID(n),1 if n else 2,1)
        else:maze.paint(x-w/2,y-h/2,x+w/2,y+h/2,0,2 if dr else k['layer'],ID(n),1 if dr else 0,2)
    for r,d in parts.items():
        if r.startswith('H'):
            x,y,_=d['at']
            maze.paint(x,y,x,y,2.25 if head else 3.25,2,-1,2,1)
    if not head:maze.paint(0,6,6.4,59,0,2,-1,2,2)
    supply(track,via)
def register(k):
    for z in ([0,1] if k['hole'] else [k['layer']]):trees[k['n']].add(point(k['x'],k['y'],z))
def route(n):
    maze.clear()
    left=ns[n][:]
    
    def near(k):
        x,y=k['x'],k['y']
        return min((x-X)**2+(y-Y)**2 for X,Y in roots)
    roots=[(k['x'],k['y']) for k in left if point(k['x'],k['y'],k['layer']) in trees[n] or (k['hole'] and point(k['x'],k['y'],1) in trees[n])]
    if not roots:
        k=left.pop(0);register(k);roots.append((k['x'],k['y']))
    for a in trees[n]:maze.target(a)
    bad=[]
    while left:
        k=min(left,key=near) if roots else left[0];left.remove(k)
        start=point(k['x'],k['y'],k['layer'])
        count=maze.route(ID(n),start,int(k['hole']>0),0,out)
        if not count:bad.append(k['r']+'.'+k['pin']);continue
        path=out[:count]
        coords.update(path)
        coords.update(N+a%P for a,b in zip(path,path[1:]) if abs(a-b)==P)
        roots.append((k['x'],k['y']))
        register(k);maze.target(start)
        if k['hole']:maze.target(start+P)
        for a in path:maze.target(a)
        a=0
        for i in range(1,len(path)):
            if i+1<len(path) and path[i+1]-path[i]==path[i]-path[i-1]:continue
            x,y,z=xyz(path[a]);X,Y,Z=xyz(path[i])
            if z!=Z:via(n,x,y)
            else:track(n,.16,z,(x,y),(X,Y))
            a=i
    return bad
if __name__=='__main__':
    setup()
    order=[n for n in ns if not n.startswith('unconnected')]
    first=[n for n in ('USB_DP','USB_DM','USB_DP_SOC','USB_DM_SOC','TG','BG','SW','SW11','SW6','CAN_H','CAN_L','SCK','MOSI',G) if n in ns]
    order=first+sorted(set(order)-set(first),key=lambda n:(-len(ns[n]),n))
    live=True;N=P*2
    fixed={n:val.copy() for n,val in trees.items()}
    seeds=tracks.copy(),vias.copy()
    routes={};best=1e8;coords=set()
    def stamp(n,i):
        if n in routes:maze.stamp(routes[n][0],len(routes[n][0]),i)
    def conflict(n,history):
        stamp(n,-1);a=routes[n][0];v=maze.penalty(a,len(a),history);stamp(n,1)
        return v
    for it in range(175):
        maze.epoch(min(2400,18+it*12))
        for n in order:
            if it and not conflict(n,0) and not routes[n][-1]:continue
            stamp(n,-1)
            tracks.clear();vias.clear();coords.clear()
            trees[n]=fixed.get(n,set()).copy()
            bad=route(n)
            routes[n]=((c.c_int*len(coords))(*coords),tracks.copy(),vias.copy(),bad)
            stamp(n,1)
        err={n:v for n in order if (v:=conflict(n,4+it//5))}
        failed={n:routes[n][-1] for n in order if routes[n][-1]}
        score=sum(err.values())+10000*len(failed)
        print(it,score,len(err),list(err) if len(err)<10 else '',failed,flush=True)
        if score<best:
            best=score
            tr=seeds[0]+sum([r[1] for r in routes.values()],[])
            vs=seeds[1]+sum([r[2] for r in routes.values()],[])
            if not score:
                for x in range(2,Wmm-1,4):
                    for y in range(2,Hmm-1,4):
                        for dx,dy in [(0,0),(1,1),(-1,1),(1,-1),(-1,-1)]:
                            a=point(x+dx,y+dy)
                            if maze.freevia(a):
                                vs.append([G,x+dx,y+dy]);break
            (Tpath/'routes.json').write_text(json.dumps([tr,vs]))
        if not score:break
        random.Random(423+it).shuffle(order)

    if best:raise RuntimeError(f'Unresolved routing conflicts, score {best}')
