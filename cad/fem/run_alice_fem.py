"""Static equivalent-load checks. Studio Python -B. Newton, mm and MPa."""
from pathlib import Path
import os, sys, json, subprocess, hashlib
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from alice_paths import build_env
WORK=ROOT/'.cache/fem'
WORK.mkdir(exist_ok=True,parents=True)
os.chdir(WORK)
os.environ.update(build_env())
for key in ['TEMP','TMP','TMPDIR','APPDATA','LOCALAPPDATA','USERPROFILE','HOME']:
    os.environ[key]=str(WORK)
os.environ['OMP_NUM_THREADS']='1'
sys.path.insert(0,str(WORK/'vendor'))
import numpy as np
import gmsh
CCX=Path('C:/Program Files/FreeCAD 26.3/bin/ccx.exe')
OUT=ROOT/'cad/exports/gate1_final/fem_stress_report.json'


def mesh(name,size):
    gmsh.initialize(readConfigFiles=False)
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.model.occ.importShapes(name+'.step')
        gmsh.model.occ.synchronize()
        assert len(gmsh.model.getEntities(3))==1
        gmsh.option.setNumber('Mesh.MeshSizeMax',size)
        gmsh.option.setNumber('Mesh.MeshSizeMin',size*.35)
        gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary',0)
        if name in ('tibia','knee'):
            gmsh.option.setNumber('Mesh.MinimumCirclePoints',14)
            gmsh.option.setNumber('Mesh.MeshSizeFromCurvature',12)
            gmsh.option.setNumber('Mesh.MeshSizeMin',1.25)
        gmsh.model.mesh.generate(3)
        gmsh.option.setNumber('Mesh.SecondOrderLinear',1)
        gmsh.model.mesh.setOrder(2)
        gmsh.write(name+'.msh')
        ids,xyz,_=gmsh.model.mesh.getNodes()
        tags,tets=gmsh.model.mesh.getElementsByType(11)
        quality=gmsh.model.mesh.getElementQualities(tags,'minDetJac')
        if quality.min()<=0:
            raise ValueError('Inverted mesh elements')
        return ids,xyz.reshape(-1,3),tets.reshape(-1,10)[:,[0,1,2,3,4,5,6,7,9,8]]
    finally:
        gmsh.finalize()


def parse(name):
    results={}
    field=None
    for line in open(name+'.frd'):
        if line.startswith(' -4'):
            field=line.split()[1]
            results[field]={}
        if line.startswith(' -1') and field in results:
            results[field][int(line[3:13])]=[float(line[i:i+12]) for i in range(13,len(line.rstrip()),12)]
    return results


def solve(name,size):
    ids,points,elements=mesh(name,size)
    x,y,z=points.T
    leg=name in ('knee','tibia')
    if leg:
        sine=np.sqrt(115**2-70**2)/115.
        cosine=70./115.
        rad=np.hypot(x,z)
        if name=='tibia':
            fixed=((rad<=20.01)&(abs(y-106.5)<1e-4))|((rad<4.09)&(y<=60.01))
            loaded=((abs(y-112.35)<1e-4)&(np.hypot(x,z+115)<=14))|((abs(np.hypot(x,z+115)-11.05)<.22)&(y>152)&(y<159.01))
            vertical=np.array([sine,0.,cosine])
            axle=np.array([0.,131.5,-115.])
            note='Horn footprint and idler pin supported. Shared hub flange and outboard bearing loads. Side load includes tread offset.'
        else:
            fixed=(abs(z-44.5)<1e-4)&(y<=103.40001)
            loaded=((abs(rad-7.04)<.22)&(y<64.31))|((abs(rad-7.15)<.22)&(y>99.69))
            vertical=np.array([-sine,0.,cosine])
            axle=np.array([2*115*sine*cosine,131.5,115*(sine*sine-cosine*cosine)])
            note='Femur end fixed. Radial and side loads on two coaxial seats. Pitch reaction via opposing case walls, not through rolling elements.'
        F=120.*vertical+np.array([0.,20.,0.])
        target=axle-55.*vertical
        couple=np.zeros(3)
    elif name=='carry':
        fixed=abs(y)>=45
        loaded=(abs(z-70)<1e-4)&(abs(y)<=36)
        F=np.array([0.,0.,165.])
        target=np.array([-30.5,0.,70.])
        couple=np.zeros(3)
        note="90 mm free span. Both embedded ends clamped. Finger force on central 72 mm of underside."
    else:
        fixed=np.hypot(x,z)<=2.19
        loaded=(abs(x-30)<1e-4)&(abs(y)<=15)&(abs(z)<=10)
        F=np.array([-50.,0.,0.])
        target=np.array([30.,0.,0.])
        couple=np.array([0.,-3000.,0.])
        note="Shoulder pitch clevis bores fixed, 50 N compression plus 60 mm eccentricity on web. Self-righting brace load, no motor strength claim."
    if min(fixed.sum(),loaded.sum())<6 or (fixed&loaded).any():
        raise ValueError('Missing loading patch')
    p=points[loaded]
    ref=p.mean(axis=0)
    M=couple+np.cross(target-ref,F)
    u=p-ref
    force=F/len(p)+np.cross(np.linalg.solve(np.eye(3)*np.sum(u*u)-u.T@u,M),u)
    if name=='knee':
        # A journal cannot transmit torque about its spin axis. Route that
        # couple through opposing pressure patches in the servo cradle.
        my=np.cross(target,F)[1]
        force-=np.cross(np.linalg.solve(np.eye(3)*np.sum(u*u)-u.T@u,[0.,my,0.]),u)
        top=(abs(x+12.55)<1e-4)&(z>=14)&(z<=33.91)&(y>=64.3)&(y<=99.7)
        low=(abs(x-12.55)<1e-4)&(z>=-11.6)&(z<=5)&(y>=64.3)&(y<=99.7)
        nodes=top|low
        t=points[nodes]
        # Exact resultant and couple despite nonuniform node spacing.
        matrix=np.array([np.ones(len(t)),t[:,2],t[:,1]-82])
        load=np.linalg.lstsq(matrix,[0,my,0],rcond=None)[0]
        assert (load[top[nodes]]<=0).all() and (load[low[nodes]]>=0).all()
        loads=np.zeros_like(points)
        loads[loaded]=force
        loads[nodes,0]+=load
        loaded|=nodes
        force=loads[loaded]
        u=points[loaded]-ref
    assert np.allclose(force.sum(0),F) and np.allclose(np.cross(u,force).sum(0),M)
    with open(name+'.inp','w') as f:
        f.write('*HEADING\nALICE '+name+'\n*NODE,NSET=NALL\n')
        for n,xyz in zip(ids,points):
            f.write(str(n)+','+','.join(f'{v:.9f}' for v in xyz)+'\n')
        f.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
        for n,elem in enumerate(elements,1):
            f.write(str(n)+','+','.join(map(str,elem))+'\n')
        f.write('*MATERIAL,NAME=PLA_CF\n*ELASTIC\n2800.,0.35\n*SOLID SECTION, ELSET=EALL,MATERIAL=PLA_CF\n*BOUNDARY\n')
        for n in ids[fixed]:
            f.write(f'{n},1,3,0.\n')
        f.write('*STEP\n*STATIC\n*CLOAD\n')
        for n,row in zip(ids[loaded],force):
            for i,v in enumerate(row,1):
                f.write(f'{n},{i},{v:.10f}\n')
        f.write('*NODE FILE\nU,RF\n*EL FILE\nS\n*END STEP\n')
    with open(name+'.log','w') as log:
        subprocess.run([str(CCX),'-i',name],stdout=log,stderr=log,check=True,timeout=300)
    if 'Job finished' not in Path(name+'.log').read_text():
        raise ValueError('Incomplete solve')
    res=parse(name)
    def data(key):
        return np.asarray([res[key][i] for i in ids])
    reaction=data('FORC')[fixed].sum(0)
    disp=np.linalg.norm(data('DISP'),axis=1)
    xx,yy,zz,xy,yz,xz=data('STRESS').T
    stress=np.sqrt(.5*((xx-yy)**2+(yy-zz)**2+(zz-xx)**2)+3*(xy**2+yz**2+xz**2))
    sf=30./stress.max()
    extra={}
    if leg:
        extra.update(axle_mm=axle.tolist(),contact_mm=target.tolist(),vertical_N=120.,lateral_N=20.,
                     moment_about_knee_Nmm=np.cross(target-[0.,82.,0.],F).tolist(),
                     vertical_unit=vertical.tolist())
        if name=='tibia':
            shares=[force[mask].sum(0) for mask in [y[loaded]<131.5,y[loaded]>131.5]]
            extra['arm_resultants_N']=[s.tolist() for s in shares]
            extra['arm_vertical_N']=[float(s@vertical) for s in shares]
            assert min(extra['arm_vertical_N'])>0 and np.isclose(sum(extra['arm_vertical_N']),120)
    return dict(component=name, fixture=note, nodes=len(ids), C3D10=len(elements),mesh_size_mm=size,**extra,
                load_N=F.tolist(),couple_Nmm=couple.tolist(),reaction_N=reaction.tolist(),
                peak_MPa=float(stress.max()),peak_location_mm=points[stress.argmax()].tolist(),
                peak_displacement_mm=float(disp.max()),safety_factor=float(sf),
                required_safety_factor=3 if leg else 2,passed=bool(sf>=(3 if leg else 2) and disp.max()<=2. and np.linalg.norm(reaction+F)<.2),
                step_sha256=hashlib.sha256(Path(name+'.step').read_bytes()).hexdigest(),
                result='.cache/fem/'+name+'.frd')


if __name__=='__main__':
    ledger=json.loads((OUT.parent/'mass_report.json').read_text())
    rev=ledger['leg_revision']
    report=dict(material='PLA-CF. Linear elastic homogeneous approximation using interlayer allowable.',
                baseline_kg=rev['baseline_robot_kg'],legs_delta_g=rev['delta_g'],robot_kg=ledger['total_mass_kg'],
                equivalent_vertical_g=120/(9.81*ledger['total_mass_kg']),
                load_case='One standing leg in local CAD axes, +120 N vertical at hub with +20 N outboard at tread. Mirrored for other side. Fixed load magnitudes include impact.',
                E_MPa=2800,nu=.35,yield_MPa=30,required_safety_factor=2,
                provisional_deflection_limit_mm=2.,gmsh=gmsh.__version__,solver='CalculiX 2.23',
                limitations='Equivalent static load, rigid attachments, ideal bonded clevis halves and femur pad. Bearing reactions imposed, gearbox isolation not measured. Validate bond, printed infill, fatigue, joint slip and impact on hardware.',
                cases=[])
    for name,h in [('knee',3.4),('tibia',4.6),('shoulder',2.9),('carry',3.4)]:
        try:
            case=solve(name,h)
        except Exception as e:
            case=dict(component=name,passed=False,error=repr(e))
        report['cases'].append(case)
        print(case,flush=True)
        prior=json.loads((ROOT/'cad/leg_baseline.json').read_text())['safety_factors']
        report['passed']=len(report['cases'])==4 and all(c['passed'] and
            c['safety_factor']+1e-6>=prior.get(c['component'],0) for c in report['cases'])
        OUT.write_text(json.dumps(report,indent=2,allow_nan=False))
    if not report['passed']:
        sys.exit(2)

