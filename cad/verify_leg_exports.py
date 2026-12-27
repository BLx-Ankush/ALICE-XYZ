"""Reconstruct the six moving leg inertias independently from exported part ownership."""
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'cad/exports/gate1_final'
URDF=ROOT/'simulation/alice_23dof.urdf'
MJCF=ROOT/'rl_training/alice_23dof.xml'

def numbers(node,key):
    return np.fromstring(node.attrib[key],sep=' ')

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def verify():
    ledger=json.loads((OUT/'mass_report.json').read_text())
    u,m=ET.parse(URDF),ET.parse(MJCF)
    links={link.get('name') for link in u.findall('link')}
    children=[j.find('child').get('link') for j in u.findall('joint')]
    assert len(set(children))==len(children) and links-set(children)=={'pelvis'}
    reached={'pelvis'}
    while reached!=links:
        more={j.find('child').get('link') for j in u.findall('joint')
              if j.find('parent').get('link') in reached}-reached
        assert more and more<=links
        reached.update(more)
    for v in u.findall('./link/visual/geometry/mesh'):
        assert (URDF.parent/v.get('filename')).stat().st_size>84
    results={}
    seen=set()
    for side in 'LR':
        parent='pelvis'
        ref=np.array([0.,0.,.195])
        for prefix,child in [('hip_pitch_','thigh_'+side),('knee_pitch_','shank_'+side),
                             ('wheel_','wheel_'+side+'_body')]:
            joint=u.find(f"./joint[@name='{prefix+side}']")
            link=u.find(f"./link[@name='{child}']")
            body=m.find(f".//body[@name='{parent}']/body[@name='{child}']")
            assert joint.find('parent').get('link')==parent and joint.find('child').get('link')==child
            step=numbers(joint.find('origin'),'xyz')
            np.testing.assert_allclose(step,numbers(body,'pos'),atol=1e-12)
            np.testing.assert_array_equal(numbers(body.find('joint'),'axis'),[0,1,0])
            assert body.find('joint').get('name')==prefix+side
            ref+=step
            names={v.get('name') for v in link.findall('visual')}
            assert names=={g.get('mesh') for g in body.findall('geom') if g.get('mesh')}
            assert not seen.intersection(names)
            seen.update(names)
            parts=[ledger['parts'][k] for k in sorted(names)]
            masses=np.array([p['mass_kg'] for p in parts])
            xyz=np.array([p['com_mm'] for p in parts])/1000
            center=np.average(xyz,weights=masses,axis=0)
            # Translate using the weighted second central moment.
            covariance=(xyz-center).T@np.diag(masses)@(xyz-center)
            I=sum(np.array(p['inertia_kg_m2']) for p in parts)+np.eye(3)*np.trace(covariance)-covariance
            tensor=I[[0,1,2,0,0,1],[0,1,2,1,2,2]]
            ui=link.find('inertial')
            mi=body.find('inertial')
            inertias=[numbers(mi,'fullinertia'),[float(ui.find('inertia').get(k))
                       for k in ('ixx','iyy','izz','ixy','ixz','iyz')]]
            for t in inertias:
                np.testing.assert_allclose(tensor,t,rtol=0,atol=1e-12)
            for c in [numbers(mi,'pos'),numbers(ui.find('origin'),'xyz')]:
                np.testing.assert_allclose(center-ref,c,rtol=0,atol=1e-12)
            for mass in [float(mi.get('mass')),float(ui.find('mass').get('value'))]:
                assert abs(masses.sum()-mass)<1e-12
            if child.startswith('shank'):
                uc=link.findall('collision')
                mc=body.findall("geom[@group='3']")
                assert len(uc)==len(mc)==15
                for a,b in zip(uc,mc):
                    np.testing.assert_allclose(numbers(a.find('origin'),'xyz'),numbers(b,'pos'),atol=1e-12)
                    np.testing.assert_allclose(numbers(a.find('origin'),'rpy'),numbers(b,'euler'),atol=1e-12)
                    np.testing.assert_allclose(numbers(a.find('geometry/box'),'size'),2*numbers(b,'size'),atol=1e-12)
            results[child]=dict(parts=len(parts),mass_kg=float(masses.sum()),
                                max_tensor_error_kg_m2=float(np.max(abs(np.array(inertias)-tensor))))
            parent=child
    assert seen|{'drive_hip_pitch_L','drive_hip_pitch_R'}==set(ledger['leg_revision']['components_g'])
    report=dict(passed=True,links=results,urdf_sha256=sha(URDF),mjcf_sha256=sha(MJCF),
                mass_sha256=sha(OUT/'mass_report.json'))
    (OUT/'leg_exports.json').write_text(json.dumps(report,indent=2))
    print(results)

if __name__=='__main__':
    verify()
