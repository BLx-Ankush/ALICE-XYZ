"""Sheet resistance from KiCad segments and a rasterized two-plane return network."""
import sys,json,math,hashlib,re
from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'.cache/board1/vendor'))
from shapely.geometry import Point,LineString,Polygon,box
import shapely
pcb=ROOT/'pcb/pelvis_power_board/alice_pelvis_power.kicad_pcb'
t=ROOT/'.cache/board1'
s=pcb.read_text()
tr,vs=json.loads((t/'routes.json').read_text())
pads=json.loads((t/'pads.json').read_text())
assert s.count('(type "copper") (thickness 0.07)')==2
sheet=1.724e-8/70e-6
def trace(n,func):
    selected=[(x,y,X,Y,w) for k,w,l,x,y,X,Y in tr if k==n and func(w,l,x,y,X,Y)]
    assert selected
    for x,y,X,Y,w in selected:
        assert '(start %g %g)'%(100+x,75+y) in s and '(end %g %g)'%(100+X,75+Y) in s
    return dict(mm=sum(math.dist((x,y),(X,Y)) for x,y,X,Y,w in selected),mOhm=1000*sheet*sum(math.dist((x,y),(X,Y))/w for x,y,X,Y,w in selected),segments=selected)
def conductors(z):
    fs=[]
    for a in s.split('(filled_polygon')[1:]:
        if ('F.Cu' if not z else 'B.Cu') not in a[:55]:continue
        pts=[(float(x)-100,float(y)-75) for x,y in re.findall(r'\(xy ([\d.]+) ([\d.]+)\)',a.split('(pts')[1].split('\n\t\t\t)')[0])]
        if len(pts)>2:fs.append(Polygon(pts).buffer(0))
    for n,w,l,x,y,X,Y in tr:
        if l==z and n=='GND':fs.append(LineString([(x,y),(X,Y)]).buffer(w/2))
    for k in pads:
        if k['n']!='GND' or z!=k['layer'] and not k['hole']:continue
        x,y,w,h=k['x'],k['y'],k['w'],k['h']
        fs.append(Point(x,y).buffer(w/2) if k['round'] else box(x-w/2,y-h/2,x+w/2,y+h/2))
    for n,x,y in vs:
        if n=='GND':fs.append(Point(x,y).buffer(.275))
    return shapely.union_all(fs)
def ground(step=.125):
    xx=np.arange(0,85,step);yy=np.arange(0,60,step)
    mesh=np.array([shapely.contains_xy(conductors(i),xx[None,:],yy[:,None]) for i in [0,1]])
    ids=np.full(mesh.shape,-1);N=mesh.sum();ids[mesh]=np.arange(N)
    edges=[]
    for i,j in [(ids[:,1:],ids[:,:-1]),(ids[:,:,1:],ids[:,:,:-1])]:
        ok=(i>=0)&(j>=0)
        edges.append((i[ok],j[ok],np.full(ok.sum(),1/sheet)))
    z=[];contacts={}
    for name,x,y,d in [('via',x,y,.25) for n,x,y in vs if n=='GND']+[(k['r']+'.'+k['pin'],k['x'],k['y'],k['hole']) for k in pads if k['n']=='GND' and k['hole']]:
        i,j=ids[:,round(y/step),round(x/step)]
        assert min(i,j)>=0
        z.append((i,j,math.pi*d*20e-6/1.6/1.724e-8))
        contacts[name]=i
    edges.append(list(zip(*z)))
    i,j,g=[np.concatenate(a) for a in zip(*edges)]
    H=coo_matrix((np.r_[g,g,-g,-g],(np.r_[i,j,i,j],np.r_[i,j,j,i])),(N,N)).tocsc()
    H.setdiag(H.diagonal()+1.e-10)
    ports=['J5.4','J6.2','J7.2','J5.2','J6.4']
    I=np.zeros((N,len(ports)))
    I[contacts['J1.1']]=-1.
    for a,b in enumerate(ports):I[contacts[b],a]=1.
    v=spsolve(H,I)
    return {p:1000*(v[contacts[p],a]-v[contacts['J1.1'],a]) for a,p in enumerate(ports)}
if __name__=='__main__':
    tracks={n:trace(n,lambda w,*a:w>=2.2) for n in ['PACK','SAFE','FUSED']}
    M='+12V_MOTOR'
    S='+11V6_SERVO_LEG'
    tracks['motor_feed']=trace(M,lambda w,l,x,y,X,Y: (not l and x<50 and w==2.25) or (l and w==3.4) or (not l and w==3.5))
    tracks['sw']=trace('SW11',lambda w,l,x,y,X,Y:w>=2.2)
    tracks['inductor_to_sense']=trace('LSENSE',lambda w,*a:w>=2.2)
    tracks['servo_far']=trace(S,lambda w,l,x,y,X,Y: (w==2.85 and y>=13.1 and x==68.5 and Y>=41.5) or w==2.5 or (w==2.85 and x>70 and y>41))
    # Main vertical segment is fed at 25.1 mm, not at the upper end.
    for k in ('mm','mOhm'):tracks['servo_far'][k]-=12*(1 if k=='mm' else 1000*sheet/2.85)
    tracks['hub_far']=trace(M,lambda w,l,x,y,X,Y:(l and w==2.4))
    tracks['dump']=trace(M,lambda w,l,x,y,X,Y:l and x<=23 and y<=14.8 and w==2.35)
    tracks['plane_bus']=trace(M,lambda w,l,x,y,X,Y:l and x==22.7 and w>2.8)
    result=dict(pcb_sha256=hashlib.sha256(pcb.read_bytes()).hexdigest(),sheet_ohms=sheet,tracks=tracks,return_mOhm=ground(),notes='70 um Cu at 20 C. Conservative full segment sums including terminal runouts. Two layer ground sheet at 0.125 mm pitch, vias 20 um plating, pad centers as injection points. Geometry-derived estimates, no physical four-wire measurements.')
    print(result['return_mOhm'],{k:v['mOhm'] for k,v in tracks.items()})
    (ROOT/'pcb/exports/board1_copper.json').write_text(json.dumps(result,indent=2))
