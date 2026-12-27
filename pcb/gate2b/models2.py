import FreeCAD as App, Part
from context2 import *
import re, hashlib,json,csv
V=App.Vector
def envelope(n):
    if n.startswith('Molex'):
        qty=int(n.split('1x0')[1][0])
        L=3*(qty-1)
        housing=Part.makeBox(L+13.1-6,6.25,9.95,V(-3.55,-3.55,0))
        for i in range(qty):
            housing=housing.cut(Part.makeBox(2.5,3.5,6,V(3*i-1.25,-1.85,4.2)))
            housing=housing.fuse(Part.makeBox(.65,.65,7.8,V(3*i-.325,-.325,-3.25)))
        return housing
    x,y,z=next(v for k,v in [('HTSSOP',(6.6,9.7,1.2)),('L_',(6.3,6.3,3)),('PowerPAK',(6.15,5.15,1.2)),('TSSOP',(6.55,6.55,1.2)),('TQFN',(3,3,1)),('VQFN',(3,3,1))] if n.startswith(k))
    return Part.makeBox(x,y,z,V(-x/2,-y/2,0))
src=B/(name+'.kicad_pcb')
f=src.read_text(encoding='utf8')
models={}
lib=Path(os.environ['KICAD10_3DMODEL_DIR'])
for s in sorted(set(re.findall(r'\(model "(.+?)"',f))):
    k=Path(s).stem
    dest=lib/s.split('/',1)[1]
    if dest.exists():models[k]='stock'
    else:
        dest=T/(k+'.step')
        envelope(k).exportStep(str(dest))
        models[k]='envelope'
    f=f.replace(s,dest.as_posix())
(T/'export.kicad_pcb').write_text(f,encoding='utf8')
out='board3_crown' if idx==4 else f'board{idx}'
data=json.loads((T/'design.json').read_text())
(E/(out+'_models.json')).write_text(json.dumps(dict(models=models,pcb_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),placement=data),indent=2))
with (E/(out+'_bom.csv')).open('w',encoding='utf-8-sig',newline='') as h:
    w=csv.writer(h)
    w.writerow(['Reference','Value','Side','Assembly','Footprint','X mm','Y mm','Angle','Nets in pin order'])
    for r,d in data.items():
        if not d['fp']:continue
        w.writerow([r,d['value'],'B' if d.get('back') else 'F','DNP' if d.get('dnp') else 'Review',d['fp'],*d['at'],' | '.join(n or 'NC' for n in d['nets'].values())])
