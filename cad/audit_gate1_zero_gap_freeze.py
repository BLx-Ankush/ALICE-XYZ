"""Independent OCCT freeze audit. Run via run_precision.py under ALICE."""
import FreeCAD as App
import Part
import json, sys, math, itertools, time, hashlib, csv, os
from pathlib import Path
import numpy as np
CAD=Path(__file__).resolve().parent
ROOT=CAD.parent
FULL=CAD/'ALICE_Full_23DOF_Assembly.FCStd'
OUT=CAD/'exports/gate1_final'
DIR=OUT/'precision_audit'
TMP=ROOT/'.cache/precision'
DIR.mkdir(exist_ok=True)
V=App.Vector
def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def write(path,d):
    path.write_text(json.dumps(d,indent=2,allow_nan=False,default=lambda v:v.item()),encoding='utf8')
def load(f=FULL):
    d=App.openDocument(str(f))
    try:
        return {o.Name:o.Shape.copy() for o in d.Objects if hasattr(o,'Shape')}
    finally:
        App.closeDocument(d.Name)
def box(s):
    b=s.BoundBox
    return (b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax)
def lower(a,b):
    return math.sqrt(sum(max(0,a[i]-b[i+3],b[i]-a[i+3])**2 for i in range(3)))
def split(p):
    return {k+'#'+str(i+1):v for k,s in p.items() for i,v in enumerate(s.Solids)}
def graph(p,exhaust=False,source=FULL):
    revision=sha(source)
    parts=split(p)
    names=sorted(parts)
    def tight(s):
        b=s.optimalBoundingBox()
        return (b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax)
    sizes={n:tight(s) for n,s in parts.items()}
    edges=[]
    parents={n:n for n in names}
    near={n:(1e10,'') for n in names}
    def find(n):
        while parents[n]!=n:n=parents[n]
        return n
    tree=[]
    pairs=sorted((lower(sizes[a],sizes[b]),a,b) for a,b in itertools.combinations(names,2))
    cache={}
    reused=0
    prior=ROOT/'.cache/release1/baseline/cad'
    if (prior/FULL.name).exists() and '--cold' not in sys.argv:
        from precision_delta import proof
        ledger_path=prior/'exports/gate1_final/gate1_zero_gap_freeze_audit.json'
        old=read(ledger_path)
        table=ledger_path.parent/'precision_audit/pair_distances.csv'
        assert sha(prior/FULL.name)==old['assembly_sha256'] and sha(table)==old['distance_table']['sha256']
        a0,a1=proof(prior/FULL.name),proof(source)
        same={k for k in a0 if a0[k]==a1.get(k)}
        with table.open() as f:
            for a,b,lb,d in list(csv.reader(f))[1:]:
                if d and {a.partition('#')[0],b.partition('#')[0]}<=same:cache[a,b]=float(d)
        print('payload-matched pairs',len(cache),flush=True)
    if '--resume-service' in sys.argv:
        from precision_delta import proof
        prev=TMP/'before_service'
        a0=proof(prev/FULL.name)
        a1=proof(source)
        assert set(a0)==set(a1)==set(p) and sha(prev/FULL.name)==read(prev/'graph.json')['assembly']
        changed={n for n in a0 if a0[n]!=a1[n]}
        assert changed==set(read(prev/'changes.json'))
        with (prev/'pair_distances.csv').open() as io:
            for a,b,lb,d in list(csv.reader(io))[1:]:
                if d and not {a.split('#')[0],b.split('#')[0]}&changed:cache[a,b]=float(d)
    if '--resume-floor' in sys.argv:
        from precision_delta import proof
        a0=proof(TMP/'floor.FCStd')
        a1=proof(source)
        assert set(a0)==set(a1)==set(p) and sha(TMP/'floor.FCStd')==read(TMP/'floorgraph.json')['assembly']
        assert {k for k in a0 if a0[k]!=a1[k]}=={'torso'}
        with (TMP/'floorpairs.csv').open() as io:
            for a,b,lb,d in list(csv.reader(io))[1:]:
                if d and 'torso#1' not in (a,b):cache[a,b]=float(d)
    checked=0
    t=time.monotonic()
    with (DIR/'pair_distances.csv').open('w',newline='') as f:
        wr=csv.writer(f)
        wr.writerow(['a','b','certified_lower_bound_mm','exact_mm'])
        for lb,a,b in pairs:
            if not exhaust and (a,b) not in cache and lb>max(.5,near[a][0],near[b][0])+1e-6:
                wr.writerow([a,b,lb,''])
                continue
            if (a,b) in cache:
                dist=cache[a,b]
                reused+=1
            else:dist=parts[a].distToShape(parts[b])[0]
            if not math.isfinite(dist) or dist<0:raise ValueError((a,b,dist))
            wr.writerow([a,b,lb,dist])
            checked+=1
            if (a,b) not in cache and (checked-reused)%50==0:
                print('pairs',checked,a,b,round(time.monotonic()-t,1),flush=True)
                f.flush()
            if a.split('#')[0]!=b.split('#')[0]:
                near[a]=min(near[a],(dist,b))
                near[b]=min(near[b],(dist,a))
            if dist<=.5:edges.append((dist,a,b))
    for dist,a,b in sorted(edges):
        x,y=find(a),find(b)
        if x!=y:
            parents[x]=y
            tree.append((dist,a,b))
    groups={}
    for n in names:groups.setdefault(find(n),[]).append(n)
    comps=sorted(groups.values(),key=len,reverse=True)
    result=dict(assembly=revision,solids=len(names),features=len(p),connected_components=len(comps),
        component_sizes=list(map(len,comps)),disconnected=comps[1:],nearest_external_mm=near,
        max_nearest_external_mm=max(v[0] for v in near.values()),edges=edges,spanning_forest=tree,
        max_tree_interface_mm=max(x[0] for x in tree),pairs=len(pairs),exact_calls=checked,reused_byte_identical_pairs=reused,
        method='Per-solid distToShape. AABB separation only prunes pairs provably beyond both nearest neighbours and beyond 0.50 mm.' if not exhaust else 'Exhaustive OCCT distToShape',
        passed=len(groups)==1 and all(d<=.5 for d,b in near.values()))
    print(len(groups),comps[1:],sorted(near.items(),key=lambda u:u[1],reverse=True)[:8],flush=True)
    write(DIR/'graph.json',result)
if __name__=='__main__' and 'graph' in sys.argv:
    path=TMP/'stage'/FULL.name if '--stage' in sys.argv else FULL
    graph(load(path),'--all' in sys.argv,path)


def interfaces(g):
    # Import only the design inventory (part names and specified tolerance).
    # All actual distances come from this run's per-solid OCCT graph.
    inventory=read(OUT/'pose_audit.json')['standing_neutral']['mates']['checks']
    specs=[(item['a'],item['b'],item['limit_mm'][1]) for item in inventory]
    for i in range(1,7):
        prefix='stewart_'+str(i)+'_'
        for a,b in [('horn','linkage_pin'),('linkage_pin','ball_base'),('nut_base','ball_base'),
                    ('upper_stud','ball_head'),('ball_head','nut_head'),('tie_rod','ball_head'),('tie_rod','ball_base')]:
            specs.append((prefix+a,prefix+b,.5))
        specs.append(('head_plate',prefix+'upper_stud',.5))
    for a,b in [('pelvis','battery_4s1p_lifepo4'),('torso_pcb2_standoffs','torso'),('pelvis_pcb1_standoffs','pelvis')]:
        specs.append((a,b,.5))
    checks=[]
    covered=set()
    for a,b,t in specs:
        links=[e for e in g['edges'] if {a,b}=={n.split('#')[0] for n in e[1:]}]
        gap=min([e[0] for e in links],default=None)
        for d,x,y in links:covered.update([x,y])
        checks.append(dict(a=a,b=b,limit_mm=t,gap_mm=gap,passed=gap is not None and gap<=t+1e-8))
    missed=sorted(set(g['nearest_external_mm'])-covered)
    return dict(checks=checks,uncovered_solids=missed,maximum_declared_gap_mm=max(x['gap_mm'] for x in checks if x['gap_mm']!=None),
        limiting_mates=[x for x in checks if x['gap_mm'] is not None and x['gap_mm']>=.499999],
        passed=not missed and all(x['passed'] for x in checks))

def verify_matrix(g):
    """Validate every CSV row and independently recover connectivity from distances."""
    path=DIR/'pair_distances.csv'
    digest=sha(path)
    names=sorted(g['nearest_external_mm'])
    missing=set(itertools.combinations(names,2))
    graph={n:set() for n in names}
    near={n:math.inf for n in names}
    blanks=[]
    edges=set()
    proof_file=DIR/'distance_witnesses.json'
    proof=read(proof_file) if proof_file.exists() else {}
    witnesses=proof.get('checks',[]) if proof.get('assembly')==g['assembly'] else []
    by_pair={(r['a'],r['b']):r for r in witnesses}
    confirmed=[]
    with path.open(newline='') as f:
        rows=csv.reader(f)
        assert next(rows)==['a','b','certified_lower_bound_mm','exact_mm']
        for a,b,lb,value in rows:
            missing.remove((a,b))
            lb=float(lb)
            assert math.isfinite(lb) and lb>=0
            if not value:
                blanks.append((a,b,lb))
                continue
            d=float(value)
            assert math.isfinite(d) and d>=0 and d>=lb-1.e-4,(a,b,d,lb)
            if (a,b) in by_pair:
                r=by_pair[a,b]
                w=r['witness']
                assert abs(lb-r['lower_bound_mm'])<1.e-6
                assert abs(d-r['face_minimum_mm'])<1.e-5 and abs(math.dist(w['a_mm'],w['b_mm'])-d)<1.e-5
                confirmed.append(r)
            if a.partition('#')[0]!=b.partition('#')[0]:
                near[a]=min(near[a],d)
                near[b]=min(near[b],d)
            if d<=.5:
                edges.add((d,a,b))
                graph[a].add(b)
                graph[b].add(a)
    assert not missing and len(names)==g['solids']
    assert all(lb>max(.5,near[a],near[b]) for a,b,lb in blanks)
    assert all(abs(g['nearest_external_mm'][n][0]-v)<1e-7 for n,v in near.items())
    assert edges=={tuple(e) for e in g['edges']}
    pending=set(names)
    sizes=[]
    while pending:
        group={pending.pop()}
        todo=list(group)
        while todo:
            newly_found=graph[todo.pop()]&pending
            todo.extend(newly_found)
            pending-=newly_found
            group.update(newly_found)
        sizes.append(len(group))
    total=len(names)*(len(names)-1)//2
    assert sorted(sizes,reverse=True)==g['component_sizes'] and len(sizes)==g['connected_components']
    assert total==g['pairs'] and total-len(blanks)==g['exact_calls'] and digest==sha(path)
    if not blanks:assert len(confirmed)==len(witnesses)
    return dict(sha256=digest,pairs=total,exact=total-len(blanks),bounds_only=len(blanks),shell_cross_checks=confirmed,
                edges=len(edges),components=len(sizes),max_nearest_mm=max(near.values()))

def ledger():
    from precision_delta import combine
    import zipfile,xml.etree.ElementTree as ET
    source=sha(FULL)
    reports={k:read(DIR/(k+'.json')) for k in ['graph','axes','optics','cliff','hardware','loop_travel','service_final','stair_loop','sync','meshes']}
    reports['motion']=combine()
    reports['stair_approach']=read(DIR/'stair_approach.json')
    for key in ['limb_wiring','stewart_equivalence','antenna_motion']:
        reports[key]=read(DIR/(key+'.json'))
    for n,x in reports.items():
        if n!='meshes':assert x['assembly']==source,(n,x['assembly'],source)
    g=reports['graph']
    matrix=reports['distance_table']=verify_matrix(g)
    g['remaining_exact_calls']=matrix['bounds_only']
    mates=reports['interfaces']=interfaces(g)
    s=reports['sync']
    eq=reports['stewart_equivalence']
    loom=reports['limb_wiring']
    mass_receipt=read(OUT/'mass_report.json')['mass_gates']
    assert eq['mjcf']==s['xml'] and eq['urdf']==s['urdf'] and s['sdf']['sha256']==sha(ROOT/'simulation/alice_23dof.sdf')
    assert [p['head_mm_deg'] for p in eq['poses']]==[p['head_mm_deg'] for p in reports['motion']['poses']]
    for file,key in [(ROOT/'simulation/alice_23dof.urdf','urdf'),(ROOT/'rl_training/alice_23dof.xml','xml'),(OUT/'mass_report.json','mass_report')]:
        assert sha(file)==s[key]
    for file in (CAD/'subassemblies').glob('*.FCStd'):assert sha(file)==s['subassemblies'][file.name]['sha256']
    opt=reports['optics']
    hw=reports['hardware']
    motion=reports['motion']
    cameras=opt['stereo']
    axes=reports['axes']
    travel=reports['loop_travel']
    service=reports['service_final']
    stair=reports['stair_loop']
    approach=reports['stair_approach']
    step_min=min(r for d in stair['parts'].values() for r in d['radii_mm'])
    min_terrain=min(d['terrain_gaps_mm']['top_step'] for d in stair['parts'].values())
    from precision_motion import bodies,vec
    fr=bodies()
    urdf=ET.parse(ROOT/'simulation/alice_23dof.urdf')
    mjcf=ET.parse(ROOT/'rl_training/alice_23dof.xml')
    limits={}
    for j in urdf.findall('joint'):
        n=j.get('name')
        if n.startswith('head_'):
            limits[n]=[float(j.find('limit').get(tag)) for tag in ('lower','upper')]
    cranks={}
    for i in range(1,7):
        n='stewart_'+str(i)
        rod=fr[n+'_rod']['origin']
        head=rod+1000*vec(mjcf.find(f".//connect[@name='ball_head_{i}']"),'anchor')
        errors=[np.linalg.norm(o-axes['heim'][n+'_ball_'+end]['center_mm']) for o,end in [(rod,'base'),(head,'head')]]
        cranks[n]=dict(frame_mm=fr[n+'_crank']['origin'].tolist(),anchor_errors_mm=errors,range_rad=vec(fr[n+'_crank']['joint'],'range').tolist())
    sample_limits=[]
    for pose in motion['poses']:
        h=pose['head_mm_deg']
        for j,val in zip(['surge','sway','heave','roll','pitch','yaw'],[*[x/1000 for x in h[:3]],*np.deg2rad(h[3:])]):
            lo,hi=limits['head_'+j]
            if not lo<=val<=hi:sample_limits.append([pose['index'],j,val])
    reports['stewart_mapping']=dict(urdf_virtual_limits_SI=limits,mjcf_actuators=cranks,
        sampled_virtual_limit_violations=sample_limits,maximum_anchor_error_mm=max(max(v['anchor_errors_mm']) for v in cranks.values()))
    sim=read(OUT/'physics_smoke.json')
    reports['mujoco']=sim
    def camera(path):
        with zipfile.ZipFile(path) as z:return ET.fromstring(z.read('GuiDocument.xml')).find('Camera').attrib
    atlas=OUT/'alice_12panel_precision_atlas.png'
    pngs=sorted(DIR.glob('??_*.png'))
    wiring=OUT/'hip_shoulder_knee_wiring_atlas.png'
    reports['images']={f.name:dict(sha256=sha(f),width=int.from_bytes(f.read_bytes()[16:20],'big'),height=int.from_bytes(f.read_bytes()[20:24],'big')) for f in [atlas,wiring,*pngs]}
    summary=dict(solids=g['solids'],connected_components=g['connected_components'],interfaces=len(mates['checks']),
        solid_pairs=matrix['pairs'],exact_distances=matrix['exact'],bounds_only=matrix['bounds_only'],
        max_interface_gap_mm=mates['maximum_declared_gap_mm'],max_nearest_external_mm=g['max_nearest_external_mm'],
        max_coaxial_error_mm=axes['max_offset_mm'],max_measured_angle_deg=axes['max_angle_deg'],
        samples=len(motion['poses']),collisions=sum(len(p['collisions']) for p in motion['poses']),
        max_swivel_deg=max(p['max_angle_deg'] for p in motion['poses']),heim_violations=sum(v[0]>26 for p in motion['poses'] for v in p['swivels_deg_error_mm'].values()),
        max_heim_center_error_mm=max(p['max_error_mm'] for p in motion['poses']),
        lidar_deg=opt['lidar']['spine_only_clear_deg'],tof_pyramids=sum(len(a) for a in reports['cliff']['poses'].values()),
        skin_mm=[min(opt['skin_mm']),max(opt['skin_mm'])],mass_kg=s['mass_kg'],srs_budget_kg=5.5,mass_margin_kg=5.5-s['mass_kg'],
        head_solver_max_mm=eq['max_mm'],head_solver_max_deg=eq['max_deg'],head_solver_poses=len(eq['poses']),
        limb_harness_poses=len(loom['records']),
        hip_minimum_radius_mm=min(min(d['radii_mm']) for row in loom['records'].values() for n,d in row.items() if 'hip' in n),
        arm_minimum_radius_mm=min(min(d['radii_mm']) for row in loom['records'].values() for n,d in row.items() if 'arm' in n),
        mass_spread_g=s['max_mass_spread_g'],max_common_frame_error_mm=max(d['origin_error_mm'] for d in s['common_joints'].values()),
        max_visual_error_mm=max(s['visual_origin_error_mm'].values()),max_mesh_error_mm=max(x['max_vertex_error_mm'] for x in reports['meshes']['parts'].values() if x['max_vertex_error_mm'] is not None),
        max_link_tensor_error_kg_m2=max(r['max_tensor_error'] for v in s['engines'].values() for r in v['links'].values()),
        simulation_ticks=sum(t['ticks'] for t in sim['tests']),atlas_panels=len(pngs),
        minimum_service_bend_mm=min(travel['minimum_bend_radius_mm'],step_min),minimum_step_gap_mm=min_terrain,
        stair_approach_stations=len(approach['stations']),minimum_approach_gap_mm=approach['min_step_gap_mm'],
        closest_approach_at_mm=min(approach['stations'],key=lambda r:min(r['terrain_gaps_mm'].values()))['advance_mm'],
        service_pinch_mm3=travel['pinch_mm3'],
        peak_service_intersection_mm3=max(x['peak_overlap_mm3'] for x in service['records']))
    checks=dict(single_component=g['passed'],all_declared_interfaces=mates['passed'],all_pairwise_exact=g['exact_calls']==g['pairs'],
        saved_view=camera(FULL)==camera(TMP/'entry.FCStd'),measured_axes=axes['measured_pass'],all_requested_shaft_hardware_modeled=not axes['limitations'],
        randomized_motion=motion['passed'] and summary['samples']==25,stereo=abs(opt['baseline_mm']-60)<.02 and all(not x['opaque_cone_mm3'] and not any(x['opaque_ray_mm']) for x in cameras.values()),
        oled_samples=all(not x['failed_samples'] and x['oled_visor_overlap_mm3']<1e-8 for x in cameras.values()),
        ports=not any(opt['ports_blocked_mm'].values()),skin=1.5<=min(opt['skin_mm'])<=max(opt['skin_mm'])<=1.9,
        lidar=summary['lidar_deg']>=354 and set(opt['lidar']['opaque_sections_mm3'])=={'torso_waist_aero_ribs'},
        cliff=reports['cliff']['passed'] and summary['tof_pyramids']==24,board_and_battery_mounts=all(x['passed'] for x in hw['mounts'].values()),
        spine_and_drive_entries=all(x['clear'] for k,x in hw['paths'].items() if 'knee' not in k),
        head_cable=bool(hw['umbilical_ends']) and min(x[0] for x in hw['umbilical_ends'])>=7.5-1e-7 and all(hw['paths'][k]['clear'] for k in ['head_entry','board2_neck']),
        external_knee_service_loop=travel['passed'] and service['passed'] and stair['passed'] and min_terrain>0 and summary['minimum_service_bend_mm']>=15 and
            summary['peak_service_intersection_mm3']==0 and all(hw['paths']['knee_to_hub_'+s]['clear'] for s in 'LR'),
        stair_service_approach=approach['passed'] and approach['min_radius_mm']>=15 and approach['min_step_gap_mm']>0
            and [r['advance_mm'] for r in approach['stations']]==list(range(61))
            and all(r['passed'] and not r['intersections_mm3'] and abs(r['protected_length_mm']-350)<1e-5 for r in approach['stations']),
        antenna_revolutes=reports['antenna_motion']['passed'] and len(reports['antenna_motion']['sides'])==2,
        spline_bosses=all(axes['interfaces']['stewart_'+str(i)]['spline_teeth']==25 for i in range(1,7)),
        continuous_limb_bores=all(x['clear'] for x in hw['paths'].values()) and not hw['unresolved'] and
            loom['passed'] and len(loom['records'])==31 and summary['arm_minimum_radius_mm']>=12 and summary['hip_minimum_radius_mm']>=15 and
            all(len(r)==4 and all(x['passed'] and not x['intersections_mm3'] for x in r.values()) for r in loom['records'].values()),
        cross_engine_neutral=s['passed'],mesh_sync=reports['meshes']['passed'] and set(reports['meshes']['parts'])==set(s['parts']),
        srs_mass_budget=s['mass_kg']<=5.5 and mass_receipt['budget_passed'] and mass_receipt['srs_budget_kg']==5.5,
        cross_file_mass_sync=s['max_mass_spread_g']<=.1 and mass_receipt['sync_passed'] and max(mass_receipt['engine_deltas_g'].values())<=.1,
        physical_stewart_branches=not s['grouping_differences'] and all('stewart_'+str(i) in s['common_joints'] for i in range(1,7)),
        sdf_closed_loops=s['sdf']['passed'] and len(s['sdf']['closed_chains'])==6,
        closed_loop_equivalence=eq['passed'] and len(eq['poses'])==25 and eq['max_mm']<=.15 and eq['max_deg']<=.15,
        mujoco=sim['passed'] and summary['simulation_ticks']==400 and abs(sim['mass_kg']-s['mass_kg'])<1e-7,
        atlas=len(pngs)==12 and reports['images'][atlas.name]['width']>=5000 and reports['images'][wiring.name]['width']>=4000)
    poses=read(OUT/'pose_audit.json')
    if len(poses)==6 and all(p['assembly_sha256']==source for p in poses.values()):
        reports['six_modes']={k:{a:v for a,v in p.items() if a in ('passed','invalid','balance','optics','clashes')} for k,p in poses.items()}
        checks['six_modes']=all(p['passed'] for p in poses.values())
        summary['folded_height_mm']=poses['fold_to_carry_pod']['balance']['height_mm']
        summary['balanced_pitch_deg']=poses['forward_arm_grasp_250g']['balance']['pitch_deg']
    else:checks['six_modes']=False
    checks['stewart_anchors_and_limits']=not sample_limits and reports['stewart_mapping']['maximum_anchor_error_mm']<.02
    for name in ['spec_tests','leg_geometry','leg_exports','fem_stress_report','file_audit']:
        info=read(OUT/(name+'.json'))
        matched=info.get('assembly_sha256',source)==source
        if name=='fem_stress_report':matched=abs(info['robot_kg']-s['mass_kg'])<1e-8
        if name=='spec_tests':matched=info['tests']==18 and sha(ROOT/'test_alice_spec.py')==info['suite_sha256']
        checks[name]=matched and info['passed']
        if matched:reports[name]=info
    gate=read(OUT/'gate1_status.json')
    earlier=gate.get('checks',{})
    checks['full_gate_regression']=bool(gate.get('assembly_sha256')==source and
        {'six_poses','static_fem','simulation','orca_receipts','23_drives','spec_tests','mesh_coverage'}<=set(earlier)
        and all(earlier.values()))
    checks['fem_margin']=all(c['safety_factor']>=max(2.,c['required_safety_factor']) for c in reports['fem_stress_report']['cases'])
    summary['open']=[k for k,v in checks.items() if not v]
    result=dict(FREEZE_READY_FOR_GATE2=all(checks.values()),assembly_sha256=source,checks=checks,summary=summary,
        provenance=dict(entry=sha(TMP/'entry.FCStd'),recovered_upgrade=sha(TMP/'upgrade.FCStd'),saved_camera=camera(FULL),pair_csv='precision_audit/pair_distances.csv'),
        limitations=['The 25 random poses are sampled configurations, not swept-volume certification between samples.',
            'The 61 stair approach stations prescribe an evolving reverse bend with a 22 mm radius. Full knee travel uses the ordinary tangent family. Physical behavior during lift and passive shaping remain unverified.',
            'OEM motors and boards are envelopes. Mass uses audited slicing and BOM values. Bench scale and press fits remain unqualified.',
            'The shaft audit measures 25T land geometry, not an OEM flank gauge. Bearing preload and actuator internals require vendor checks.',
            'The modeled routes cover board exits to the femur recess and forearm port plus the separate knee lead. Connector pinouts, electrical continuity and fatigue are unqualified.',
            'The CAD pose generator bends the leads. Rigid engine visuals and neutral inertias do not simulate flexible cable dynamics.',
            'URDF has open branches plus dependent head coordinates. SDF closes six ball anchors. Physics equivalence uses MJCF under zero-gravity unloaded torque drive.',
            'Optical geometry assumes transmitting windows. No acoustic gain, sealing or optical transmission claim.'],
        **reports)
    write(DIR/'verified_motion.json',motion)
    write(OUT/'gate1_zero_gap_freeze_audit.json',result)
    if gate.get('assembly_sha256')!=source:
        gate=dict(assembly_sha256=source,dof=sim['nu'],mass_kg=s['mass_kg'],physical_bench_mass_qualification='pending',
                  filament_g=read(OUT/'mass_report.json')['print_g'],slice_jobs=len(read(OUT/'slicer_receipts.json')),
                  previous_report='.cache/precision/before/gate1_status.json')
    gate.update(status='PRECISION_AUDIT_PASS' if result['FREEZE_READY_FOR_GATE2'] else 'PRE_PCB_HOLD',
                FREEZE_READY_FOR_GATE2=result['FREEZE_READY_FOR_GATE2'],precision_ledger='gate1_zero_gap_freeze_audit.json',
                precision_summary=summary,precision_checks=checks)
    write(OUT/'gate1_status.json',gate)
    print('freeze',result['FREEZE_READY_FOR_GATE2'],summary,flush=True)
if __name__=='__main__' and 'ledger' in sys.argv:ledger()

if __name__=='__main__' and (len(sys.argv)==1 or 'evidence' in sys.argv or 'plates' in sys.argv):
    # The two phases can run separately after the six standard life modes.
    # The ledger checks the assembly and engine hashes of their inputs.
    import subprocess
    from precision_motion import sweep
    from precision_axes import axes
    from precision_optics import optics,cliff
    from precision_hardware import hardware
    from service_travel import verify
    from service_approach import check as check_approach
    from precision_sync import compare
    from precision_pairs import complete
    from service_stair import stair
    from release_capture import publish
    from precision_antenna import verify as check_antenna
    sys.path.insert(0,str(ROOT))
    from alice_paths import STUDIO_VENV_PYTHON
    if 'plates' not in sys.argv:
        p=load()
        if len(sys.argv)==1:graph(p)
        axes(p)
        hardware(p)
        verify()
        stair()
        check_approach()
        optics(p)
        cliff(p)
        check_antenna()
        compare(p)
        subprocess.run([str(STUDIO_VENV_PYTHON),'-B',str(CAD/'precision_mesh.py')],check=True)
        if len(sys.argv)==1:sweep(p)
    if 'evidence' not in sys.argv:
        publish()
        subprocess.run([str(STUDIO_VENV_PYTHON),'-B',str(CAD/'stewart_equivalence.py'),'fresh'],check=True)
        for job in ['render_precision_atlas','render_service_loop','render_wiring_atlas']:
            subprocess.run([sys.executable,'-B',str(CAD/(job+'.py'))],check=True)
        if len(sys.argv)==1:
            complete()
            ledger()
