"""Read the SDFormat result as its own frame graph. Compare to MJCF and CAD."""
from precision_motion import *
SDF=ROOT/'simulation/alice_23dof.sdf'
def check(s):
    root=ET.parse(SDF).getroot()
    assert root.tag=='sdf' and tuple(map(int,root.get('version').split('.')))>=(1,9)
    model=root.find('model')
    fr=bodies()
    mj=ET.parse(ROOT/'rl_training/alice_23dof.xml')
    ur=ET.parse(ROOT/'simulation/alice_23dof.urdf')
    def ar(n):return np.fromstring(n.text,sep=' ')
    frames={}
    results={}
    for l in model.findall('link'):
        n=l.get('name')
        ref=s['engines']['mjcf']['links'][n]
        t=l.find('inertial')
        assert not np.any(ar(t.find('pose'))[3:]) and not np.any(ar(l.find('pose'))[3:])
        origin=frames[n]=1000*ar(l.find('pose'))[:3]
        mass=float(t.findtext('mass'))
        com=origin+1000*ar(t.find('pose'))[:3]
        tensor=np.array([[float(t.findtext('inertia/i'+''.join(sorted([i,j])))) for j in 'xyz'] for i in 'xyz'])
        vis={node.get('name'):node for node in l.findall('visual')}
        assert set(vis)==set(ref['parts']) and len(vis)==len(l.findall('visual'))
        for k,v in vis.items():
            assert (SDF.parent/v.findtext('geometry/mesh/uri')).resolve()==(SDF.parent/'alice_meshes'/(k+'.stl')).resolve()
            x=mj.find(".//geom[@name='"+k+"']")
            assert np.linalg.norm(ar(v.find('pose'))[:3]-vec(x,'pos'))<1e-7 and not np.any(ar(v.find('pose'))[3:])
        results[n]=dict(kg=mass,frame_error_mm=float(np.linalg.norm(origin-fr[n]['origin'])),com_error_mm=float(np.linalg.norm(com-ref['com_mm'])),
            mass_error_g=abs(mass-ref['cad_kg'])*1000,tensor_error=float(np.max(abs(tensor-ref['inertia_kg_m2']))))
    assert set(fr)==set(frames) and len(fr)==len(model.findall('link'))
    joints={x.get('name'):x for x in model.findall('joint')}
    assert len(joints)==len(model.findall('joint')) and not set(joints)&set(fr)
    errors={}
    used=set()
    for child,b in fr.items():
        if child in ('pelvis','head_plate'):continue
        j=b['joint']
        n='torso_mount' if j is None else j.get('name')
        ss=joints[n]
        used.add(n)
        assert ss.findtext('child')==child and ss.findtext('parent')==b['parent'] and ss.find('pose') is None
        expected='fixed' if j is None else {'hinge':'revolute','slide':'prismatic','ball':'ball'}[j.get('type')]
        assert ss.get('type')==expected
        if expected in ('revolute','prismatic'):
            assert np.linalg.norm(ar(ss.find('axis/xyz'))-vec(j,'axis'))<1e-10
            if j.get('range'):assert np.allclose([float(ss.findtext('axis/limit/'+k)) for k in ['lower','upper']],vec(j,'range'),rtol=0,atol=1e-10)
    for i in range(1,7):
        tag='stewart_'+str(i)
        name='ball_head_'+str(i)
        used.add(name)
        joint=joints[name]
        free=tag+'_rod'
        a=joint.find('pose')
        assert joint.get('type')=='ball' and a.get('relative_to')==joint.findtext('parent')==free and joint.findtext('child')=='head_plate'
        conn=mj.find("equality/connect[@name='"+name+"']")
        assert conn.get('body1')==free and conn.get('body2')=='head_plate'
        upper=frames[free]+1000*ar(a)[:3]
        err=np.linalg.norm(upper-frames[free]-1000*vec(conn,'anchor'))
        base=tag+'_crank'
        for axis in ['yaw','pitch','roll']:
            j=ur.find("joint[@name='"+tag+"_ball_"+axis+"']")
            assert j.get('type')=='continuous' and j.find('parent').get('link')==base
            base=j.find('child').get('link')
        assert base==free
        errors[tag]=dict(upper_anchor_mm=upper.tolist(),anchor_error_mm=err)
    assert used==set(joints)
    mass=sum(d['kg'] for d in results.values())
    passed=all(d['frame_error_mm']<.05 and d['com_error_mm']<.05 and d['mass_error_g']<=.1 and d['tensor_error']<1e-9 for d in results.values()) and abs(mass-s['mass_kg'])<=.0001 and max(x['anchor_error_mm'] for x in errors.values())<.02
    return dict(sha256=sha(SDF),version=root.get('version'),links=results,joint_count=len(joints),closed_chains=errors,mass_kg=mass,passed=passed,
        scope='Independent XML layout, link inertia, visual frame, joint topology, axes, ranges and anchor audit. Solver exercise uses MuJoCo.')

