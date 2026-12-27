"""ALICE Gate 2B. Run with cad/run_precision.py fc from workspace root."""
from gate2_interfaces import *
import precision_motion as pm, stewart_ik as ik, build_pass1b_arms as arms, release_loops
import numpy as np, itertools,time
Z=V(0,0,1)
def read(f):return json.loads(f.read_text(encoding='utf-8-sig'))
def box(x,y,z,X,Y,Z):return Part.makeBox(X-x,Y-y,Z-z,V(x,y,z))
def tube(x,y,z,z1,r,hole=0):
    s=Part.makeCylinder(r,z1-z,V(x,y,z))
    return s.cut(Part.makeCylinder(hole,z1-z+2,V(x,y,z-1))) if hole else s
def apply(s,m):
    a=s.copy()
    a.transformShape(App.Matrix(*m.flatten()),False)
    return a
def tr(s,x,y,z):
    a=s.copy();a.translate(V(x,y,z));return a
def cylinder_centers(s,r):
    return [list(f.Surface.Center)[:2] for f in s.Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-r)<1e-5]
def component_set(i):
    label={2:'board2_torso',3:'board3_head',4:'board3_crown'}[i]
    path=OUT/(label+'.step')
    tag={2:'board2',3:'board3',4:'board3_crown'}[i]
    devices=read(OUT/(tag+'_models.json'))['placement']
    offset={2:(-9.5,-42.5,275.15),3:(-21,14,411.05),4:(-18,6,477.25)}[i]
    def world(s):
        v=s.copy()
        if i==2:v.rotate(V(),Z,90)
        v.translate(V(*offset))
        return v
    items={};service={}
    def add(n,s,c):items[n]=(world(s),c)
    raw=Part.read(str(path))
    solids=sorted(raw.Solids,key=lambda s:-s.Volume)
    core=solids[0];h=1.6 if i==2 else 1.
    assert abs(bounds(core)[5]-(1.44 if i==2 else .91))<1e-5
    for u,s in enumerate(solids):
        a=tr(s,0,0,.08 if i==2 else .045)
        col='pcb_dark' if not u else ('charcoal_soft' if bounds(a)[5]>h+1 else 'silver_metal')
        add('FR4' if not u else 'STEP_%03d'%u,a,col)
    for n,d in devices.items():
        if not n.startswith('J'):continue
        x,y,angle=d['at']
        size=len(d['nets'])
        if i==2 and n in ('J1','J18'):
            from trunk_hardware import lug
            add('mate_'+n,lug(x,-y,1),'silver_metal')
            continue
        if i==2 and n=='J14':
            add('mate_'+n,box(x-2.875,-y+2.476,1.8,x+2.875,-y+8.476,5.9),'pearl_rear')
            continue
        if 'Micro-Fit' in d['fp']:
            length=(size-1)*3
            # External housing column from top of header to end of strain relief.
            solid=box(-3.55,-3.55,11.59,length+3.55,2.7,24.3)
        else:
            gh='JST_GH' in d['fp']
            w=(size-1)*(1.25 if gh else 1)+(4.5 if gh else 4.0)
            height=h+.04+(4.2 if gh else 4.32)
            q=2.5 if gh else 2.15
            solid=box(-w/2,-q,height,w/2,q,height+(7.6 if gh else 5.7))
        solid.rotate(V(),Z,angle)
        solid.translate(V(x,-y,0))
        if n=='J15':
            # Unplug vertically, then withdraw horizontally above the 283.05 mm sill.
            a,b,c,A,B,C=bounds(solid)
            service['J15_access']=world(box(a,b,c,A,B,C+8).fuse(box(a,b,c+8,A,112,C+8)).removeSplitter())
        else:add('mate_'+n,solid,'pearl_rear')
    data=dict(step_sha256=digest(path),step_solids=len(solids),core_bounds=bounds(core),core_volume_mm3=core.Volume,
        mated=[k for k in items if k.startswith('mate')],max_height_above_board_mm=max(bounds(v)[5] for v,c in items.values())-offset[2]-h)
    return items,service,data

def fixtures():
    # A keyed center sleeve locates the cradle in the existing 12 mm floor opening.
    # Four replaceable 0.3 mm adhesive feet hold it against the head deck.
    f={}
    def add(k,s,c='charcoal_soft'):f[k]=(s,c)
    mount=[(x,y) for x in (-18,18) for y in (-11,11)]
    carrier=tube(0,0,395.25,406.25,5.84,4.3)
    for x in [-18,18]:
        beam=box(min(x,0),-1.6,404.25,max(x,0),1.6,406.25).cut(tube(0,0,404,407,4.3))
        carrier=carrier.fuse(beam).fuse(box(x-1.6,-11,404.25,x+1.6,11,406.25))
    for i,(x,y) in enumerate(mount):
        add('bond_'+str(i),tube(x,y,398.05,398.35,2.95),'amber_led')
        carrier=carrier.fuse(tube(x,y,398.35,411.05,2.45)).cut(tube(x,y,405,412,.85))
        add('M2_'+str(i),tube(x,y,406.4,412.06,.82).fuse(tube(x,y,412.06,413.35,1.8)),'silver_metal')
    # A rear spine carries the touch coupon close to the electrode.
    carrier=carrier.fuse(box(-27,-2,404.25,-17,2,406.25)).fuse(box(-27,-2,406.25,-24,2,475.45)).fuse(box(-27,-4,475.45,-4,4,476.95))
    carrier=carrier.removeSplitter()
    assert carrier.isValid() and len(carrier.Solids)==1
    add('removable_carrier',carrier)
    add('touch_bond',box(-17,-3,476.95,-5,3,477.25),'amber_led')
    add('touch_spring_15mm',tube(-5.4,3,478.25,493.25,.5),'pin_brass')
    # Two M2 posts with a cap spanning the separate camera flex bundle.
    clamp=box(16.45,-5.7,413.4,19.35,5.7,414.25)
    for y in [-4.3,4.3]:
        clamp=clamp.fuse(tube(17.9,y,412.05,413.4,1.32)).fuse(tube(17.9,y,409.7,412.05,.97))
    add('camera_flex_anchor',clamp,'charcoal_soft')
    add('camera_flex_stack',box(15.9,-2.9,412.05,20.3,2.9,412.85),'amber_led')
    return f,mount
def volume(a,b):
    cut=a.common(b)
    return sum(abs(s.Volume) for s in cut.Solids)
def report_pairs(items,targets,ignore_same=False):
    conflicts={};count=0
    for n,(a,_) in items.items():
        for k,b in targets.items():
            if ignore_same and k<=n:continue
            if not a.BoundBox.intersect(b.BoundBox):continue
            count+=1
            v=volume(a,b)
            if v>1.e-7:conflicts[n+' / '+k]=v
    return dict(pairs=len(items)*len(targets),boolean_checks=count,overlap_mm3=sum(conflicts.values()),hits=conflicts)
def prepare(p):
    allsets=[];evidence={};svc={}
    for i in [2,3,4]:
        items,service,data=component_set(i)
        if i==2:svc=service
        allsets.append(items);evidence[str(i)]=data
    b,h,c=allsets
    mech,sites=fixtures()
    h.update({'Crown_'+k:v for k,v in c.items()})
    h.update(mech)
    posts=cylinder_centers(p['torso_pcb2_standoffs'],1.25)
    assert len(posts)==4
    for i,a,r,centers in [(2,b,1.6,posts),(3,h,1.1,cylinder_centers(h['removable_carrier'][0],.85))]:
        holes=cylinder_centers(a['FR4'][0],r)
        assert len(centers)==4 and len(holes)==(4 if i==2 else 6)
        evidence[str(i)]['mount_errors_mm']=[min(math.dist(x,y) for y in holes) for x in centers]
    for n,items in [('torso',b),('head',h)]:
        proof=report_pairs(items,{k:v for k,(v,_) in items.items()},True)
        evidence[n+'_internal']=proof
        print(n,proof,flush=True)
    evidence['USB_internal']=report_pairs({k:(v,'') for k,v in svc.items()},{k:v for k,(v,_) in b.items()})
    print('USB',evidence['USB_internal'],bounds(svc['J15_access']))
    return b,h,svc,evidence
def preview():
    p=get()
    b,h,svc,r=prepare(p)
    for n,s in [('arm',b),('head_imu',h),('USB',{k:(v,'') for k,v in svc.items()})]:
        names=['loom_arm_R','loom_arm_L'] if n=='arm' else ['head_imu','head_touch_crown','head_plate','drive_antenna_L','drive_antenna_R'] if n=='head_imu' else ['torso','carry_arch']
        print(n,report_pairs(s,{k:p[k] for k in names}),flush=True)
if __name__=='__main__' and 'preview' in sys.argv:preview()
def motion(p,mode):
    # The folded scene stores posed STL exceptions with identity transforms.
    # Reconstruct the parallel linkage from the original solids for both moves.
    config=ik.build_pass1b_poses()[mode]
    cmd=config['stewart']
    h=np.array([cmd[n] for n in ('surge_x','sway_y','heave_z','roll_deg','pitch_deg','yaw_deg')])
    f=pm.bodies()
    q={v['joint'].get('name'):0. for v in f.values() if v['joint'] is not None}
    for side in 'LR':q['antenna_'+side]=math.radians(config['ant_'+side+'_back_deg']-20)
    trf,cable,sw=pm.pose(p,f,q,h)
    shift=np.eye(4)
    if mode=='fold_to_carry_pod':
        scene=read(FROZEN/'scenes'/mode/'scene.json')
        shift=np.array(scene['torso']['transform'])
        for n in p:
            if scene[n]['path'].startswith('standing_neutral_stl/') and not n.startswith(('antenna_','spring_','head','brow','stewart_','drive_stewart','drive_antenna')):
                trf[n]=np.linalg.inv(shift)@np.array(scene[n]['transform'])
    # Torso frame removes one common rigid translation, preserving all distances.
    posed={n:apply(v,trf[n]) for n,v in p.items()}
    posed['stewart_umbilical']=cable
    amode=mode if mode in arms.MODES else arms.MODES[0]
    P,F,_,_=arms.kinematics(amode)
    for side,sg in [('L',1),('R',-1)]:
        posed.update(release_loops.make(math.radians(arms.stance(amode)['base']['q_hip_'+side]),P,F,sg))
    return posed,trf['head'],dict(stewart=cmd,world_shift_mm=list(shift[:3,3]),closure_mm=max(float(x[1]) for x in sw.values()))
def bbox_group(items):
    b=App.BoundBox()
    for k,(s,_) in items.items():b.add(s.BoundBox)
    return box(b.XMin-.001,b.YMin-.001,b.ZMin-.001,b.XMax+.001,b.YMax+.001,b.ZMax+.001)
def screen(items,targets):
    # Use the containing solid as an exact negative certificate where possible.
    q=bbox_group(items)
    possible={};container=[]
    for k,t in targets.items():
        if not q.BoundBox.intersect(t.BoundBox):continue
        if volume(q,t)>1e-8:possible[k]=t
        else:container.append(k)
    data=report_pairs(items,possible)
    data.update(tested_targets=len(targets),separated_by_bounds=len(targets)-len(possible)-len(container),clear_container_cuts=container,per_item_checks=list(possible))
    return data
def main():
    before=protection()
    p=get()
    b,h,svc,reports=prepare(p)
    initial=pm.load(ROOT/'cad/ALICE_Gate2A_With_Board1.FCStd')
    one={k:v for k,v in initial.items() if k.startswith('Board1_')}
    assert len(one)>185
    print('Board1 parts',len(one))
    p.pop('pelvis_pcb_board1');p.pop('torso_pcb_board2')
    # Termination and straight central spine allocation. The two outer envelopes of the twist
    # stay within the sweep cylinder at every phase. Clip the separator to the common bore.
    loom={'power_P':(tube(-80.53,-1.14,219.1,270.45,1.06),'amber_led'),
          'power_N':(tube(-80.53,1.14,219.1,270.45,1.06),'charcoal_soft'),
          'separator':(box(-79.42,-1.9,219.1,-79.30,1.9,270.45),'pearl_rear'),
          'CAN_twist':(tube(-78.35,0,219.1,270.45,.85),'pcb_dark')}
    bore=p['torso_waist_aero_ribs']
    assert any(isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-2.65)<1e-6 for f in bore.Faces)
    gaps=[u.distToShape(v)[0] for (u,_),(v,_) in itertools.combinations(loom.values(),2)]
    reports['spine']=dict(OD_mm=5.30,conductor_OD_mm=2.12,twist_envelope_OD_mm=1.7,separator_mm=.12,
        minimum_interbundle_gap_mm=min(gaps),minimum_bore_gap_mm=min(s.distToShape(bore)[0] for s,c in loom.values()),limits='Only the 51.35 mm straight section is proven. Two 0.78 mm insulated CAN leads at 0.425 mm twist radius. Elbows, end leads, crimp retention and EMI remain unqualified.')
    assert min(gaps)>0 and reports['spine']['minimum_bore_gap_mm']>0
    Part.makeCompound([s for s,c in loom.values()]).exportStep(str(OUT/'board2_trunk_section.step'))
    one.update({'Trunk_'+n:v for n,(v,c) in loom.items()})
    poses={}
    for mode in ['standing_neutral','fold_to_carry_pod','excited_high_lift']:
        print(mode,flush=True)
        world,H,status=motion(p,mode)
        targets={**world,**one}
        head={n:(apply(s,H),col) for n,(s,col) in h.items()}
        # Test separate bounding solids to avoid a false broad-phase hit spanning the entire waist.
        groups={}
        for k,v in one.items():
            key='waist' if k.startswith('Trunk_') else 'mount' if k.startswith('Board1_chassis') else 'PCB'
            groups.setdefault(key,{})[k]=(v,'')
        cuts={k:screen(v,world) for k,v in groups.items()}
        status['board1']=dict(groups=cuts,hits={k:v['hits'] for k,v in cuts.items() if v['hits']},overlap_mm3=sum(v['overlap_mm3'] for v in cuts.values()))
        print('Board 1',status['board1']['hits'],flush=True)
        status['board2']=screen(b,targets)
        print('Board 2',status['board2']['hits'],flush=True)
        status['board3']=screen(head,{**targets,**{'Board2_'+k:v for k,(v,c) in b.items()}})
        print('Board 3',status['board3']['hits'],flush=True)
        status['service_open_rear']=report_pairs({k:(s,'') for k,s in svc.items()},{k:s for k,s in targets.items() if k!='torso_rear_service_shell'})
        print('service',status['service_open_rear'],flush=True)
        status['obstacles']=sorted(world)
        poses[mode]=status
        (T/'poses.json').write_text(json.dumps(poses,indent=2))
    scene=read(FROZEN/'scenes/standing_neutral/scene.json')
    parts={k:(s,scene[k]['color_key']) for k,s in p.items()}
    for k,s in one.items():parts[k]=(s,'pcb_dark' if k.endswith('FR4') else 'pearl_rear' if 'mate_' in k else 'charcoal_soft')
    parts.update({'Trunk_'+k:v for k,v in loom.items()})
    for tag,group in [('Board2_',b),('Board3_',h)]:parts.update({tag+n:v for n,v in group.items()})
    name='ALICE_Gate2_Complete_3Boards'
    import build_pass1a_base_torso as body
    dst=ROOT/'cad'/(name+'.FCStd')
    tmp=T/dst.name
    body.save_fcstd(tmp,name,parts)
    tmp.replace(dst)
    stored=pm.load(dst)
    assert len(stored)==len(parts)
    print('saved',dst,len(parts))
    after=protection()
    assert after==before
    result=dict(assembly_sha256=digest(dst),objects=len(parts),board1_instances=len(one)-len(loom),integrity=after,details=reports,poses=poses,
        service_envelope_mm=bounds(svc['J15_access']),service='Remove the rear service cover. Pass through the bulkhead window and lower the plug 8 mm onto J15. No carry handle removal.',
        assembly_limits=['All physical Board 1 items reused from the Rev C assembly. Its local static fit evidence stays in board1_fit.json.','All absent library model types and mating plugs use OCCT envelopes. Includes fixed harness sleeves and plug bodies. Cable runs from each handoff, latch flex and insertion tooling require separate validation.','Standing-world reference in mm. Frozen transforms for folded base. Regenerated 6-link closure, S tube and shoulder looms in each torso-relative pose.','Carrier indexed to the 12 mm central head floor port and removable adhesive feet. The four M2 centers are on the added carrier. No frozen screw holes are claimed.'])
    reports['1']=read(OUT/'board1_fit.json')
    assert reports['1']['source_sha256']==digest(OUT/'board1_pelvis.step')
    result['fit_pass']=reports['1']['fit_pass'] and max(reports['1']['mounting_errors_mm'])<.0001 and all(x['overlap_mm3']==0 for x in [reports[k] for k in ('head_internal','torso_internal','USB_internal')]+[d[k] for d in poses.values() for k in ('board1','board2','board3','service_open_rear')]) and max(reports['2']['mount_errors_mm']+reports['3']['mount_errors_mm'])<.0001 and max(d['closure_mm'] for d in poses.values())<.001
    (OUT/'gate2_complete_fit.json').write_text(json.dumps(result,indent=2))
    print('FIT',result['fit_pass'])
if __name__=='__main__' and 'preview' not in sys.argv:main()

