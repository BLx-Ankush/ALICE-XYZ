"""Read XML, accounting data, subassemblies and the actual main file independently."""
from precision_motion import *
import re
U=ROOT/'simulation/alice_23dof.urdf'
M=ROOT/'rl_training/alice_23dof.xml'
def moment(d):return np.eye(3)*np.dot(d,d)-np.outer(d,d)
def tensor(s):
    v=sum(x.Volume for x in s.Solids)
    c=sum(x.Volume*np.array(x.CenterOfMass) for x in s.Solids)/v
    J=sum(np.array(x.MatrixOfInertia.A).reshape(4,4)[:3,:3]+x.Volume*moment(np.array(x.CenterOfMass)-c) for x in s.Solids)/v
    return v,c,J
def components(p):
    report=read(OUT/'mass_report.json')
    geo=read(OUT/'cad_geometry.json')
    rec=read(OUT/'slicer_receipts.json')
    assert set(report['parts'])==set(p)==set(geo)
    parts={}
    result={}
    for k,s in p.items():
        g=report['parts'][k]
        v,c,J=tensor(s)
        ok=True
        m=g['base_mass_g']
        if k in rec:
            r=rec[k]
            f=ROOT/r['gcode']
            with f.open('rb') as stream:
                stream.seek(max(0,f.stat().st_size-131072))
                text=stream.read().decode(errors='replace')
            length=float(re.search(r'(?m)^; filament used \[mm\] = ([.0-9]+)',text)[1])
            m=length*math.pi*.875**2*.00124
            ok=(sha(f)==r['gcode_sha256'] and sha(OUT/'standing_neutral_stl'/(k+'.stl'))==r['assembly_mesh_sha256'] and abs(m-r['mass_g'])<.001)
        m=(m+g['harness_share_g'])/1000
        J=J*(m*1e-6)
        parts[k]=(m,c,J)
        diff=[abs(v-geo[k]['volume_mm3']),np.linalg.norm(c-g['com_mm']),abs(g['mass_kg']-m)*1000,np.max(abs(J-g['inertia_kg_m2']))]
        result[k]=dict(volume_mm3=v,com_mm=c.tolist(),mass_kg=m,inertia_kg_m2=J.tolist(),diff_volume_com_mass_g_inertia=diff,
            source=g['source'],receipt_ok=ok if k in rec else None,passed=ok and all(a<b for a,b in zip(diff,[.01,.05,.1,1e-9])))
    print('components',len(parts),'failures',[k for k,x in result.items() if not x['passed']],flush=True)
    return parts,result
def group(data,names):
    m=sum(data[n][0] for n in names)
    c=sum(data[n][0]*data[n][1] for n in names)/m
    J=sum(data[n][2]+data[n][0]*moment((data[n][1]-c)*.001) for n in names)
    return m,c,J
def matrix6(xx,yy,zz,xy,xz,yz):return np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
def compare(p):
    parts,receipts=components(p)
    u=ET.parse(U)
    m=ET.parse(M)
    fr=bodies()
    origins={'pelvis':np.array([0.,0.,195.])}
    joints={}
    for j in u.findall('joint'):
        n=j.get('name')
        parent=j.find('parent').get('link')
        k=j.find('child').get('link')
        o=origins[parent]+vec(j.find('origin'),'xyz')*1000
        origins[k]=o
        assert not np.any(vec(j.find('origin'),'rpy'))
        if k not in fr or j.get('type')=='fixed' or n.startswith('head_'):continue
        jm=fr[k]['joint']
        if jm.get('type')=='ball':
            assert n.endswith('_ball_roll') and np.linalg.norm(o-fr[k]['origin'])<.05
            continue
        assert jm.get('name')==n
        err=np.linalg.norm(o-fr[k]['origin'])
        axis=np.linalg.norm(vec(j.find('axis'),'xyz')-vec(jm,'axis'))
        lim=j.find('limit')
        urange=[float(lim.get(x)) for x in ('lower','upper')] if lim is not None and 'lower' in lim.attrib else []
        mrange=vec(jm,'range').tolist() if jm.get('range') else []
        js=jm.get('type')=='slide'
        joints[n]=dict(cad_frame_mm=o.tolist(),mjcf_mm=fr[k]['origin'].tolist(),origin_error_mm=err,axis_error=axis,
            urdf_range=urange,mjcf_range=mrange,passed=err<.05 and axis<1e-9 and (j.get('type')=='prismatic')==js and len(urange)==len(mrange) and np.allclose(urange,mrange,rtol=0,atol=1e-10))
    results={}
    visuals={}
    for tag,items in [('urdf',u.findall('link')),('mjcf',m.findall('.//body'))]:
        rows={}
        vis={}
        for b in items:
            name=b.get('name')
            t=b.find('inertial')
            if t is None:continue
            if tag=='urdf':
                o=origins[name]
                c=vec(t.find('origin'),'xyz')*1000+o
                mass=float(t.find('mass').get('value'))
                J=matrix6(*(float(t.find('inertia').get(k)) for k in ['ixx','iyy','izz','ixy','ixz','iyz']))
                nodes=b.findall('visual')
            else:
                assert not set(b.attrib)&{'euler','quat','axisangle'}
                o=fr[name]['origin']
                c=vec(t,'pos')*1000+o
                mass=float(t.get('mass'))
                J=matrix6(*vec(t,'fullinertia'))
                nodes=[g for g in b.findall('geom') if g.get('mesh')]
            keys=[]
            for g in nodes:
                k=g.get('name')
                assert k not in vis
                keys.append(k)
                if tag=='urdf':
                    pos=vec(g.find('origin'),'xyz')
                    assert g.find('geometry/mesh').get('filename')=='alice_meshes/'+k+'.stl'
                else:
                    pos=vec(g,'pos')
                    assert g.get('mesh')==k
                vis[k]=(name,pos*1000+o)
            expected,center,inertia=group(parts,keys)
            err=[abs(mass-expected)*1000,np.linalg.norm(c-center),np.max(abs(J-inertia))]
            rows[name]=dict(parts=keys,origin_mm=o.tolist(),cad_kg=expected,kg=mass,com_mm=c.tolist(),inertia_kg_m2=J.tolist(),mass_error_g=err[0],com_error_mm=err[1],max_tensor_error=err[2],
                passed=err[0]<.1 and err[1]<.05 and err[2]<1e-9)
        assert set(vis)==set(p)
        results[tag]=dict(links=rows,total_kg=sum(x['kg'] for x in rows.values()),passed=all(x['passed'] for x in rows.values()))
        visuals[tag]=vis
    diff={n:np.linalg.norm(visuals['urdf'][n][1]-visuals['mjcf'][n][1]) for n in parts}
    groupdiff={n:[visuals['urdf'][n][0],visuals['mjcf'][n][0]] for n in parts if visuals['urdf'][n][0]!=visuals['mjcf'][n][0]}
    mass,center,total_tensor=group(parts,parts)
    report=read(OUT/'mass_report.json')
    totals=[mass,results['urdf']['total_kg'],results['mjcf']['total_kg'],report['total_mass_kg']]
    diffmass=np.ptp(totals)*1000
    print('totals',totals,'visual max',max(diff.values()),'joints',len(joints),flush=True)
    print('failed',[n for n,d in joints.items() if not d['passed']],flush=True)
    sub={}
    seen=[]
    for f in (CAD/'subassemblies').glob('*.FCStd'):
        data=load(f)
        trans=V(0,0,231.05 if f.name.startswith(('ALICE_Torso','ALICE_Stewart')) else 0)
        rows={}
        for k,s in data.items():
            seen.append(k)
            s.translate(trans)
            v,c,J=tensor(s)
            b=parts[k]
            rows[k]=[abs(v-receipts[k]['volume_mm3']),np.linalg.norm(c-b[1]),np.max(abs(J*b[0]*1e-6-b[2])),np.max(abs(fitbox(s)-fitbox(p[k])))]
        sub[f.name]=dict(sha256=sha(f),parts=len(data),offset_mm=list(trans),errors_volume_center_inertia_bounds=rows,
            passed=all(all(e<t for e,t in zip(vals,[.01,.05,1e-9,.05])) for vals in rows.values()))
        print('sub',f.name,np.max(list(rows.values()),axis=0),flush=True)
    passed=(all(d['passed'] for d in [*receipts.values(),*joints.values(),*results.values(),*sub.values()])
        and diffmass<.1 and max(diff.values())<.05 and set(parts)==set(seen)
        and np.linalg.norm(center-report['com_mm'])<.05 and np.max(abs(total_tensor-report['inertia_kg_m2']))<1e-9)
    result=dict(assembly=sha(FULL),urdf=sha(U),xml=sha(M),mass_report=sha(OUT/'mass_report.json'),subassemblies=sub,
        missing_in_subassemblies=sorted(set(parts)-set(seen)),parts=receipts,engines=results,common_joints=joints,visual_origin_error_mm=diff,
        grouping_differences=groupdiff,description='Six physical crank branches and rods in all three exports. URDF retains six dependent head coordinates and passive XYZ ball charts. SDF and MJCF close the six upper anchors.',
        mass_kg=mass,com_mm=center.tolist(),inertia_kg_m2=total_tensor.tolist(),srs_limit_kg=5.5,margin_kg=5.5-mass)
    from precision_sdf import check
    result['sdf']=check(result)
    totals.append(result['sdf']['mass_kg'])
    result['max_mass_spread_g']=np.ptp(totals)*1000
    result['passed']=bool(passed and result['sdf']['passed'] and not groupdiff and result['max_mass_spread_g']<=.1)
    write(DIR/'sync.json',result)
if __name__=='__main__':compare(load())
