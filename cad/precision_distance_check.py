"""Disjoint solid distance by direct BRep surface minimization with safe face culling."""
from precision_motion import *
class Hull:
    def __init__(self,s):
        self.s=s
        self.faces=s.Faces
        self.box=np.array([fitbox(f) for f in self.faces])
        self.points=np.array([list(v.Point) for v in s.Vertexes])
        self.centroid=np.mean(self.points,axis=0)
def boundary(A,B):
    def nearest(p,pts):
        return pts[np.argmin(np.sum((pts-p)**2,axis=1))]
    x=A.centroid
    for i in range(3):
        y=nearest(x,B.points)
        x=nearest(y,A.points)
    best=np.linalg.norm(x-y)+1.e-5
    def cull(A,B):
        b=fitbox(B.s)
        gap=np.maximum(0,np.maximum(b[:3]-A.box[:,3:],A.box[:,:3]-b[3:]))
        return np.flatnonzero(np.linalg.norm(gap,axis=1)<=best+.00001)
    ia=cull(A,B)
    ib=cull(B,A)
    a,b=A.box[ia],B.box[ib]
    gap=np.maximum(0,np.maximum(a[:,None,:3]-b[:,3:],b[:,:3]-a[:,None,3:]))
    L=np.linalg.norm(gap,axis=2)
    ix,jx=np.where(L<=best+1e-5)
    if not len(ix):raise ArithmeticError()
    # The two face sets include the closest feature pair because their
    # certified lower bound cannot exceed any actual vertex-pair distance.
    def subset(A,i):
        return Part.makeCompound([A.faces[k] for k in np.unique(i)])
    a,b=subset(A,ia[ix]),subset(B,ib[jx])
    d=a.distToShape(b)[0]
    if not np.min(L)-1e-4<=d<=best+.0001:raise ValueError((d,best,np.min(L)))
    return d
def run():
    shapes=split(load())
    data=read(DIR/'graph.json')
    assert data['assembly']==sha(FULL)
    name=TMP/'boundary.csv'
    try:done={tuple(x[:2]):float(x[2]) for x in csv.reader(name.open())}
    except FileNotFoundError:done={}
    rows=list(csv.reader((DIR/'pair_distances.csv').open()))[1:]
    import random
    random.Random(3344).shuffle(rows)
    t=time.monotonic()
    cache={}
    def get(n):
        if n not in cache:cache[n]=Hull(shapes[n])
        return cache[n]
    idx=0
    with name.open('a',newline='') as f:
        w=csv.writer(f)
        for a,b,lb,d in rows:
            if float(lb)<.501 or (a,b) in done:continue
            try:
                v=boundary(get(a),get(b))
                if not np.isfinite(v) or v<float(lb)-.0001:raise ArithmeticError()
                if d and abs(float(d)-v)>.0001:print('difference',a,b,d,v,flush=True)
            except Exception as e:
                print('failed',a,b,e,flush=True)
                continue
            w.writerow([a,b,v,data['assembly']])
            idx+=1
            if idx%100==0:
                f.flush()
                print(idx,round(time.monotonic()-t,2),flush=True)
            if idx>=500:break
if __name__=='__main__':run()
