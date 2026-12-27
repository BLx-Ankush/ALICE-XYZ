"""DC sheet estimates for Gate 2B, directly from the routed .kicad_pcb files.
No writes to any Rev B input. Coarse mask at 0.125 mm, resistance in ohms.
"""
import sys,math,json,hashlib
from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
ROOT=Path(__file__).resolve().parents[2]
D=ROOT/'pcb'
E=D/'exports'
sys.path.insert(0,str(ROOT/'.cache/board1/vendor'))
import shapely as sh
import sexpdata as sex
def elements(node,key):return [a for a in node if isinstance(a,list) and str(a[0])==key]
def val(node,key,default=None):return next((a[1] for a in elements(node,key)),default)
def data(node,key):return next((a[1:] for a in elements(node,key)),[])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
class Board:
    def __init__(self,pcb):
        self.file=pcb
        self.doc=sex.loads(pcb.read_text(encoding='utf8'))
        stack=data(data(self.doc,'setup'),'stackup')
        self.cu=[val(layer,'thickness') for layer in elements(stack,'layer') if val(layer,'type')=='copper']
        assert self.cu==[.07,.07],self.cu
        self.pads={};self.parts={}
        for f in elements(self.doc,'footprint'):
            r=next(a[2] for a in elements(f,'property') if a[1]=='Reference')
            self.parts[r]=next(a[2] for a in elements(f,'property') if a[1]=='Value')
            x,y,*aa=data(f,'at')
            a=math.radians(aa[0] if aa else 0)
            for k in elements(f,'pad'):
                name=val(k,'net','').lstrip('/')
                if not name:continue
                dx,dy,*b=data(k,'at')
                u,v=x+dx*math.cos(a)+dy*math.sin(a),y-dx*math.sin(a)+dy*math.cos(a)
                w,h=data(k,'size')
                if b and round(b[0]/90)%2:w,h=h,w
                d=val(k,'drill',0)
                z=0 if val(k,'layers')!='B.Cu' else 1
                self.pads.setdefault(name,[]).append((r+'.'+str(k[1]),u,v,w,h,d,z,str(k[3])))
    def solve(self,n,sources,sinks,step=.125):
        if isinstance(sources,str):sources={sources:1}
        if isinstance(sinks,str):sinks={sinks:1}
        assert abs(sum(sources.values())-1)<1e-8 and abs(sum(sinks.values())-1)<1e-8
        polygons=[[],[]]
        for z in elements(self.doc,'zone'):
            if val(z,'net','').lstrip('/')!=n:continue
            for p in elements(z,'filled_polygon'):
                pts=[q[1:] for q in elements(data(p,'pts'),'xy')]
                if len(pts)>2:polygons[val(p,'layer')=='B.Cu'].append(sh.Polygon(pts).buffer(0))
        for t in elements(self.doc,'segment'):
            if val(t,'net','').lstrip('/')==n:
                polygons[val(t,'layer')=='B.Cu'].append(sh.LineString([data(t,'start'),data(t,'end')]).buffer(val(t,'width')/2))
        vias=[]
        ports={}
        for p,x,y,w,h,d,z,kind in self.pads[n]:
            geom=sh.Point(x,y).buffer(w/2) if kind=='circle' else sh.box(x-w/2,y-h/2,x+w/2,y+h/2)
            for l in ([0,1] if d else [z]):polygons[l].append(geom)
            if d:vias.append((x,y,d))
            ports.setdefault(p,[]).append((x,y,z))
        for t in elements(self.doc,'via'):
            if val(t,'net','').lstrip('/')==n:
                x,y=data(t,'at')
                vias.append((x,y,val(t,'drill')))
                for a in polygons:a.append(sh.Point(x,y).buffer(val(t,'size')/2))
        xx=np.arange(95.,191.,step);yy=np.arange(70.,146.,step)
        mesh=np.array([sh.contains_xy(sh.union_all(g),xx[None,:],yy[:,None]) for g in polygons])
        ids=np.full(mesh.shape,-1);N=mesh.sum();ids[mesh]=np.arange(N)
        edges=[]
        for i,j in [(ids[:,1:],ids[:,:-1]),(ids[:,:,1:],ids[:,:,:-1])]:
            ok=(i>=0)&(j>=0)
            edges.append((i[ok],j[ok],np.full(ok.sum(),70e-6/1.724e-8)))
        def loc(x,y):return ids[:,round((y-75+5)/step),round((x-100+5)/step)]
        for x,y,d in vias:
            i,j=loc(x,y)
            assert min(i,j)>=0
            edges.append(([i],[j],[math.pi*d*20e-6/1.6/1.724e-8]))
        i,j,g=[np.concatenate(a) for a in zip(*edges)]
        H=coo_matrix((np.r_[g,g,-g,-g],(np.r_[i,j,i,j],np.r_[i,j,j,i])),(N,N)).tocsc()
        H.setdiag(H.diagonal()+1e-10)
        drive=np.zeros(N)
        def pin(p):
            nodes=[loc(x,y)[z] for x,y,z in ports[p]]
            assert min(nodes)>=0
            return nodes
        for sign,which in [(1,sources),(-1,sinks)]:
            for p,w in which.items():
                a=pin(p)
                for node in a:drive[node]+=sign*w/len(a)
        v=spsolve(H,drive)
        avg=lambda p:float(np.mean(v[pin(p)]))
        src=sum(avg(p)*w for p,w in sources.items())
        losses={p:src-avg(p) for p in sinks}
        assert max(losses.values())<.25,(n,losses)
        return dict(net=n,source=sources,sink=sinks,step_mm=step,sheet_nodes=int(N),branch_ohms=losses,equivalent_ohms=float(np.dot(v,drive)),worst_ohms=max(losses.values()))
def b1():
    a=Board(D/'pelvis_power_board/alice_pelvis_power.kicad_pcb')
    power=json.loads((E/'board1_power_transient_report.json').read_text())
    c=json.loads((E/'board1_copper.json').read_text())
    assert sha(a.file)==power['copper_source']==c['pcb_sha256']
    assert a.parts['R13']=='1m'
    m=a.solve('+12V_MOTOR','R2.2','R13.1')
    t=a.solve('+12V_TRUNK','R13.2','J4.1')
    g=a.solve('GND','J16.1','J1.1')
    p={k:v for k,v in power['common_ohms'].items() if k not in ('via_arrays','copper')}
    p['input_tracks']=sum(c['tracks'][k]['mOhm'] for k in ['PACK','FUSED','SAFE'])*.001
    p.update(motor_to_R13=m['equivalent_ohms'],R13=.001,supply_to_J4=t['equivalent_ohms'],return_to_pack=g['equivalent_ohms'])
    return dict(pcb_sha256=sha(a.file),source_ohms=p,total_ohms=sum(p.values()),sheet_solve=[m,t,g])
if __name__=='__main__':
    a=b1()
    print(a,flush=True)
    (E/'board2_power_upstream.json').write_text(json.dumps(a,indent=2))


def b2():
    a=Board(D/'torso_expression_board/alice_torso_manip.kicad_pcb')
    targets={'J2':.2,'J3':.2,'J4':.3,'J5':.3}
    path={}
    for k,t in dict(input=('+12V_TRUNK','J1.1','Q3.5'),sw=('SW11',{'Q3.1':1/3,'Q3.2':1/3,'Q3.3':1/3},'R45.1'),
        inductor=('L_IN','R45.2','L2.1'),boost=('SW_B','L2.2',{'Q6.1':1/3,'Q6.2':1/3,'Q6.3':1/3}),sense=('LSENSE','Q6.5','R26.1'),out=('+11V6_SERVO_UPPER','R26.2',{n+'.1':w for n,w in targets.items()}),
        rtn=('GND','J18.1',{n+'.2':w for n,w in targets.items()}),
        feed6=('+12V_TRUNK','J1.1','U11.3'),feed5=('+12V_TRUNK','J1.1','D4.2'),
        iso=('VIN_ISO','D4.1','U7.3'),switch5=('SW5','U7.2','L1.2'),switch6=('SW6','U11.2','L3.2'),
        logic=('+5V_TORSO','L1.1',{'U9.1':.34,'U12.7':.3,'J7.1':.26,'J13.1':.1}),
        mcu=('+3V3_TORSO','U9.3','U8.2'),micro=('+6V0_MICRO_SERVO','L3.1',{'J6.1':.34,'J16.1':.33,'J17.1':.33})).items():
        path[k]=a.solve(*t,step=.125 if k=='rtn' else .0625)
        print(k,path[k]['worst_ohms'],flush=True)
    p={k:v['worst_ohms'] for k,v in path.items()}
    p['servo_out']=max(path['out']['branch_ohms'][k+'.1']+path['rtn']['branch_ohms'][k+'.2'] for k in targets)
    return dict(pcb_sha256=sha(a.file),ohms=p,sheet_solve=path,ref={k:a.parts[k] for k in ('U7','U9','U10','U11','R26','R45','R46','R47','R48','R49','R40','R41','R42','R43','Q3','L2')})
if __name__=='__main__':
    (E/'board2_power_copper.json').write_text(json.dumps(b2(),indent=2))

