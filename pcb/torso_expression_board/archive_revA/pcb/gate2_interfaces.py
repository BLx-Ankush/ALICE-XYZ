"""Read-only provenance and geometric interface survey, in standing world mm."""
from frozen_board1 import *
T=ROOT/'.cache/board2'
def protection():
    frozen=integrity()
    f=OUT/'gate2a_status.json'
    a=json.loads(f.read_text())
    assert a['status']=='VIRTUAL_VERIFIED_READY_FOR_GATE2B' and len(a['sha256'])==65
    assert all(digest(ROOT/k)==h for k,h in a['sha256'].items())
    archive=ROOT/'pcb/pelvis_power_board/archive_revA'
    old=json.loads((archive/'manifest.json').read_text())
    assert all(digest(archive/k)==h for k,h in old.items())
    return dict(gate1=frozen,board1_verified=len(a['sha256']),board1_status_sha256=digest(f),archive_verified=len(old))
def survey():
    p=get()
    data=dict(integrity=protection(),frame='standing world, mm',bounds={k:bounds(s) for k,s in p.items() if k.startswith(('torso','head','drive_antenna','brow','loom_arm','waist','stewart_umbilical'))})
    for key in ['torso_pcb2_standoffs','torso_pcb_board2','head_plate','head','head_rear_cap']:
        axes=[]
        for f in p[key].Faces:
            c=f.Surface
            if isinstance(c,Part.Cylinder) and c.Radius<9:
                axes.append([round(c.Radius,5),*[round(t,5) for t in c.Center],*[round(t,5) for t in c.Axis]])
        data[key]=axes
        print(key,axes[:15])
    for s in 'LR':
        f=min((f for f in p['loom_arm_'+s].Faces if isinstance(f.Surface,Part.Plane)),key=lambda f:f.distToShape(p['torso_pcb_board2'])[0])
        data['loom_'+s]=dict(endpoint=list(f.CenterOfMass),sleeve_diameter=2*math.sqrt(f.Area/math.pi))
        print(s,data['loom_'+s])
    def survey_rays(centers,axis,a,b,names):
        rows=[]
        for o in centers:
            ray=Part.makeLine(o+axis*a,o+axis*b)
            hits={}
            for k in names:
                if not p[k].BoundBox.intersect(ray.BoundBox):continue
                depth=sorted(round((v.Point-o).dot(axis),4) for v in p[k].common(ray).Vertexes)
                if depth:hits[k]=depth
            rows.append(dict(origin=list(o),hits=hits))
        return rows
    data['torso_vertical']=survey_rays([V(x,y,276.75) for x in [-9,4,23,39,55] for y in [-42,-24,0,24,42]],V(0,0,1),-12,85,['torso','torso_rear_service_shell','torso_collar_dish','torso_speaker','loom_arm_L','loom_arm_R','waist_lidar_ld19'])
    data['service']=survey_rays([V(-9.5,y,281) for y in [-28,-15,0,15,28]],V(-1,0,0),0,130,['torso','torso_rear_service_shell','carry_arch'])
    print('service',data['service'])
    data['head_cavity']=survey_rays([V(x,y,395.05) for x in [-21,-16,0,16,21] for y in [-17,0,17]],V(0,0,1),-1,115,['head','head_rear_cap','head_imu','head_touch_crown','head_plate'])
    (OUT/'gate2_interfaces.json').write_text(json.dumps(data,indent=2))
if __name__=='__main__':survey()
