"""Independent neutral STL coordinate and content audit with Studio Python."""
import numpy as np
from pathlib import Path
import xml.etree.ElementTree as ET
import json,hashlib,trimesh
root=Path(__file__).resolve().parents[1]
out=root/'cad/exports/gate1_final'
sim=root/'simulation'
u=ET.parse(sim/'alice_23dof.urdf')
m=ET.parse(root/'rl_training/alice_23dof.xml')
origins={'pelvis':np.array([0,0,195])}
def vec(a,k):return np.fromstring(a.get(k,'0 0 0'),sep=' ')*1000
for j in u.findall('joint'):
    origins[j.find('child').get('link')]=origins[j.find('parent').get('link')]+vec(j.find('origin'),'xyz')
assets={a.get('name'):a.get('file') for a in m.findall('asset/mesh')}
rows={}
for link in u.findall('link'):
    for vis in link.findall('visual'):
        k=vis.get('name')
        f=sim/vis.find('geometry/mesh').get('filename')
        assert f.resolve()==(root/'rl_training'/m.find('compiler').get('meshdir')/assets[k]).resolve()
        v=trimesh.load_mesh(f,process=False)
        neutral=trimesh.load_mesh(out/'standing_neutral_stl'/(k+'.stl'),process=False)
        p=v.triangles*1000+origins[link.get('name')]+vec(vis.find('origin'),'xyz')
        q=neutral.triangles
        err=np.max(np.linalg.norm(p-q,axis=2)) if p.shape==q.shape else None
        rows[k]=dict(triangles=len(p),max_vertex_error_mm=err,sha256=hashlib.sha256(f.read_bytes()).hexdigest(),passed=err is not None and err<.05)
print('meshes',len(rows),[n for n,x in rows.items() if not x['passed']],flush=True)
(out/'precision_audit/meshes.json').write_text(json.dumps(dict(parts=rows,passed=all(x['passed'] for x in rows.values())),indent=2,default=lambda q:q.item()))
