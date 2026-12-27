import pcbnew as p, os,sys,math,json
from pathlib import Path
from context2 import *
L=Path(os.environ['KICAD10_FOOTPRINT_DIR'])
cache={}
def fpread(lid):
    if lid in cache:return p.Cast_to_FOOTPRINT(cache[lid].Duplicate(False))
    k,v=lid.split(':')
    f=p.FootprintLoad(str(L/(k+'.pretty')),v)
    assert f,lid
    f.SetFPID(p.LIB_ID(k,v))
    cache[lid]=p.Cast_to_FOOTPRINT(f.Duplicate(False))
    return f
mm=p.ToMM
def measure(f):
    f.Reference().SetVisible(False)
    f.Value().SetVisible(False)
    b=f.GetBoundingBox(False,False)
    print(f.GetFPID().GetLibItemName(),*[round(mm(v),2) for v in (b.GetLeft(),b.GetTop(),b.GetRight(),b.GetBottom())],[(k.GetNumber(),round(mm(k.GetX()),3),round(mm(k.GetY()),3)) for k in list(f.Pads())[:4]])
if __name__=='__main__' and len(sys.argv)>1:
    for lid in sys.argv[1:]:measure(fpread(lid))
    quit()
def xy(x,y):return p.VECTOR2I(p.FromMM(100+x),p.FromMM(75+y))
def loc(v):return [round(mm(v.x)-100,5),round(mm(v.y)-75,5)]
def make():
    data=json.loads((T/'design.json').read_text())
    p.KIID.SeedGenerator(123456)
    b=p.BOARD()
    nets={}
    def net(s):
        if s not in nets:
            n=p.NETINFO_ITEM(b,s)
            b.Add(n);nets[s]=n
        return nets[s]
    pads=[]
    for r,d in data.items():
        if not d['fp']:continue

        f=fpread(d['fp'])
        f.SetReference(r)
        f.GetField(p.FIELD_T_DATASHEET).SetText(d["ds"])
        f.SetAttributes(f.GetAttributes() & ~p.FP_EXCLUDE_FROM_BOM)
        if d.get("dnp"):f.SetDNP(True)
        f.Reference().SetVisible(False)
        f.SetValue(d['value'])
        f.Value().SetVisible(False)
        b.Add(f)
        x,y,a=d['at']
        f.SetPosition(xy(x,y))
        if d.get("back"):f.Flip(f.GetPosition(),p.FLIP_DIRECTION_TOP_BOTTOM)
        f.SetOrientationDegrees(a)
        path=p.KIID_PATH()
        for i in d['path'].split('/')[1:]:path.append(p.KIID(i))
        f.SetPath(path)
        for k in f.Pads():
            i=k.GetNumber()
            n=''
            if i and i!='MP':
                fn,ty=d['pininfo'][i]
                k.SetPinFunction(fn);k.SetPinType(ty)
                n='/'+d['nets'][i] if d['nets'][i] else f'unconnected-({r}-{fn}-Pad{i})'.replace('/', '{slash}')
                k.SetNet(net(n))
            if not i and not k.GetDrillSize().x:continue
            w,h=mm(k.GetSize().x),mm(k.GetSize().y)
            if round(k.GetOrientationDegrees()/90)%2:w,h=h,w
            if k.GetShape()==p.PAD_SHAPE_CUSTOM:
                bb=k.GetBoundingBox()
                w,h=mm(bb.GetWidth()),mm(bb.GetHeight())
            pads.append(dict(r=r,pin=i,layer=int(bool(d.get('back'))),n=n.lstrip('/'),x=loc(k.GetPosition())[0],y=loc(k.GetPosition())[1],w=w,h=h,hole=mm(k.GetDrillSize().x),round=k.GetShape()==p.PAD_SHAPE_CIRCLE))
    (T/'pads.json').write_text(json.dumps(pads))
    if not head:
        for x,y,s,t in [(0,0,1,1),(85,0,-1,1),(85,65,-1,-1),(0,65,1,-1)]:
            c=p.PCB_SHAPE(b,p.SHAPE_T_ARC)
            c.SetArcGeometry(xy(x+s*3.2,y),xy(x-s*3.2/math.sqrt(2),y-t*3.2/math.sqrt(2)),xy(x,y+t*3.2))
            c.SetLayer(p.Edge_Cuts);c.SetWidth(p.FromMM(.05));b.Add(c)
        edges=[((3.2,0),(81.8,0)),((85,3.2),(85,61.8)),((81.8,65),(3.2,65)),((0,61.8),(0,3.2))]
    else:
        v=[(0,0),(Wmm,0),(Wmm,Hmm),(0,Hmm)]
        edges=zip(v,v[1:]+v[:1])
    for a,z in edges:
        c=p.PCB_SHAPE(b,p.SHAPE_T_SEGMENT);c.SetStart(xy(*a));c.SetEnd(xy(*z));c.SetLayer(p.Edge_Cuts);c.SetWidth(p.FromMM(.05));b.Add(c)
    p.SaveBoard(str(T/'placed.kicad_pcb'),b)
    p.SaveBoard(str(B/(name+'.kicad_pcb')),b)
if __name__=='__main__':make()
