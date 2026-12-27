from schematic import *
from shapely.geometry import Point,Polygon,LineString,box
import shapely
f=(B/(name+'.kicad_pcb')).read_text()
g=[]
for a in f.split('(filled_polygon')[1:]:
    a=a.split('(pts')[1].split('\n\t\t\t)')[0]
    pts=[(float(x)-100,float(y)-75) for x,y in re.findall(r'\(xy ([\d.]+) ([\d.]+)\)',a)]
    if len(pts)>2:g.append(Polygon(pts).buffer(0))
print(len(g))
tr,vs=json.loads((T/'routes.json').read_text())
pads=json.loads((T/'pads.json').read_text())
def check(z):
    fs=[]
    for a in f.split('(filled_polygon')[1:]:
        if ('F.Cu' if not z else 'B.Cu') not in a[:55]:continue
        pts=[(float(x)-100,float(y)-75) for x,y in re.findall(r'\(xy ([\d.]+) ([\d.]+)\)',a.split('(pts')[1].split('\n\t\t\t)')[0])]
        if len(pts)>2:fs.append(Polygon(pts).buffer(0))
    for n,w,l,x,y,X,Y in tr:
        if l==z and n=='GND':fs.append(LineString([(x,y),(X,Y)]).buffer(w/2))
    feet=[]
    for k in pads:
        if k['n']!='GND' or z!=k['layer'] and not k['hole']:continue
        x,y=k['x'],k['y'];fs.append(Point(x,y).buffer(min(k['w'],k['h'])/2))
        feet.append((k['r'],x,y))
    for n,x,y in vs:
        if n=='GND':fs.append(Point(x,y).buffer(.275))
    return [(p,[(n,x,y) for n,x,y in feet if p.contains(Point(x,y))]) for p in shapely.union_all(fs).geoms]
import networkx as nx
gg=nx.Graph()
for l in [0,1]:
    for i,(p,a) in enumerate(check(l)):
        gg.add_node((l,i),pads=[n for n,x,y in a],p=p)
        for n,x,y in vs+[[k['n'],k['x'],k['y']] for k in pads if k['hole']]:
            if n=='GND' and p.contains(Point(x,y)):gg.add_edge((l,i),(n,x,y))
for cc in sorted(nx.connected_components(gg),key=len,reverse=True)[1:]:
    print([n for n in cc if len(n)==3][:7], [k for n in cc for k in gg.nodes[n].get('pads',[])])
