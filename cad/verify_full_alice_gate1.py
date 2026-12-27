"""Audit the saved assembly, six life modes, independently sliced mass and joint interfaces."""
import FreeCAD as App
from build_pass1b_arms import *
import verify_pass1b_head as v1
import itertools
import hashlib

def read(name):
    return json.loads((OUT/name).read_text(encoding='utf-8'))

def save(name,data):
    (OUT/name).write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf-8')

def log(*args):
    print(*args,flush=True)

def mass_properties(p):
    ledger=read('mass_report.json')['parts']
    assert set(p)-{'test_payload_250g'}==set(ledger)
    fixed=np.zeros(3)
    moving=np.zeros(3)
    total=0.
    for n,(s,_) in p.items():
        m=ledger[n]['mass_kg'] if n in ledger else .250
        total+=m
        if leg_frame(n) in ('thigh','shank'):
            fixed+=m*np.array(s.CenterOfGravity)
        else:
            moving+=m*np.array(s.CenterOfGravity)
    return total,fixed,moving

def setup(mode,neutral):
    lean=0.
    if mode==MODES[3]:
        p,_=assemble(mode,payload=True,neutral=neutral)
        m,f,u=mass_properties(p)
        z=u[2]-195*sum([.25]+[r['mass_kg'] for n,r in read('mass_report.json')['parts'].items()
                                  if leg_frame(n) not in ('thigh','shank')])
        lean=math.degrees(math.asin(-f[0]/math.hypot(u[0],z))-math.atan2(u[0],z))
    p,sol=assemble(mode,lean,mode==MODES[3],neutral)
    pc=stance(mode)
    pc['body_pitch_deg']+=lean
    return p,sol,pc

def optics(p,pc):
    h=pc['base']['hip_z']
    pitch=pc['body_pitch_deg']
    plane=h+cfg.TORSO_Z_BASE+29
    arm_names=read('arm_frames.json')['part_links']
    scan=Part.makePlane(1200,1200,V(-600,-600,plane))
    shade={}
    arm_z=1e6
    for n,(s,_) in p.items():
        if n in ('torso_optical_band','waist_lidar_ld19'):continue
        if pitch:s=body.rot_y(s,-pitch,cz=h)
        if n in arm_names and n!='carry_arch':
            arm_z=min(arm_z,s.optimalBoundingBox().ZMin-h-cfg.TORSO_Z_BASE)
        if not v1.bbox_overlaps(scan,s):continue
        for solid in s.Solids:
            sec=solid.section(scan)
            if not sec.Edges: continue
            points=[q for e in sec.Edges for q in e.discretize(Deflection=.0002)]
            a=np.array([math.atan2(q.y,q.x) for q in points])
            span=np.ptp(np.angle(np.exp(1j*(a-a[0]))))
            shade[n]=shade.get(n,0.)+math.degrees(span)
    fov=360-sum(shade.values())
    blocked={}
    R=ik.rpy_matrix(0,pitch,0)
    for sx,sy in itertools.product([1,-1],repeat=2):
        tag=('F' if sx==1 else 'R')+('L' if sy==1 else 'R')
        sensor=p['cliff_tof_'+tag][0]
        b=np.array(next(f.Surface.Axis for f in sensor.Faces if isinstance(f.Surface,Part.Cylinder)))
        a=np.array(sensor.CenterOfGravity)+b*2.275
        ray=Part.makeLine(V(*(a+b*4)),V(*(a-b*a[2]/b[2])))
        blocked[tag]=[]
        for n,(s,_) in p.items():
            if n=='cliff_tof_'+tag:continue
            box=ray.BoundBox
            box.enlarge(2)
            if box.intersect(s.BoundBox):
                if ray.distToShape(s)[0]<2:blocked[tag].append(n)
    return dict(shadow_deg=shade,fov_deg=fov,arm_bottom_torso_mm=arm_z,tof_blocked=blocked,
                passed=bool(arm_z>=36 and fov>=354 and not any(blocked.values())))

def balance(p,pc,mode):
    m,f,u=mass_properties(p)
    c=(f+u)/m
    r=dict(mass_kg=m,com_mm=c.tolist(),pitch_deg=pc['body_pitch_deg'],passed=True)
    if mode==MODES[1]:
        wheel=p['wheel_L_wheel'][0].CenterOfGravity
        pad=p['parking_stand'][0]
        lo=pad.optimalBoundingBox().ZMin
        edge=[v for v in pad.tessellate(.05)[0] if v.z<lo+.12]
        x=np.mean([v.x for v in edge])
        a,b=wheel.x,abs(wheel.y)
        pts=np.array([[a,-b],[x,-28],[x,28],[a,b]])
        def margin(t,v):
            dx,dy=v-t
            return (dx*(c[1]-t[1])-dy*(c[0]-t[0]))/math.hypot(dx,dy)
        d=min(margin(t,v) for t,v in zip(pts,np.roll(pts,-1,axis=0)))
        r.update(polygon_mm=pts.tolist(),margin_mm=d,pad_z_mm=lo,passed=bool(d>=20 and abs(lo)<1))
    if mode==MODES[5]:
        top=max(sh.optimalBoundingBox().ZMax for sh,_ in p.values())
        dx=p['carry_arch'][0].CenterOfGravity.x-c[0]
        fingers=body.box(-240,-22,-44.9,44.9,43.1,69.9)
        fingers.translate(V(0,0,pc['base']['hip_z']+cfg.TORSO_Z_BASE))
        hits=[n for n,(s,_) in p.items() if v1.bbox_overlaps(fingers,s) and s.common(fingers).Volume>.001]
        r.update(handle_dx_mm=dx,finger_tunnel_intrusions=hits,height_mm=top,
                 passed=bool(top<=340 and abs(dx)<=20 and not hits))
    if mode==MODES[3]:
        cyl=p['test_payload_250g'][0]
        contact={}
        for side in 'LR':
            obj=cyl if side=='L' else body.mirror_y(cyl)
            contact[side]=[obj.distToShape(p[f'finger_{side}_{i}_pad'][0])[0] for i in [1,2]]
            if side=='R':
                r['right_payload_clashes']=[n for n,(s,_) in p.items() if v1.bbox_overlaps(obj,s) and obj.common(s).Volume>.001]
        axle=p['wheel_L_wheel'][0].CenterOfGravity.x
        reach=cyl.optimalBoundingBox().XMin-axle-55
        r.update(axle_error_mm=c[0]-axle,pad_gaps_mm=contact,reach_past_tire_mm=reach,
            passed=bool(abs(c[0]-axle)<=3 and reach>0 and not r['right_payload_clashes'] and
                        max(sum(contact.values(),[]))<=.01))
    return r

def neutral_parts():
    return load_fc(FULL,read('standing_neutral_stl/part_colors.json'))

def clashes(p,mode,cache):
    from release_capture import capture,involved
    cable_tests=[]
    # Cache only when both members are unchanged copies of the same saved solids
    # under one common rigid transform. Reconstructed geometry is never reused.
    arm=set(read('arm_frames.json')['part_links'])
    rebuilt=set(neck_pose(mode)[0])
    from knee_service import dynamic
    rebuilt.update(n for n in p if involved(n))
    if mode==MODES[3]:rebuilt.update(arm)
    def frame(n):
        if n in rebuilt or n.startswith('test_'):return n
        k=leg_frame(n)
        if k in ['thigh','shank']:return k+('R' if '_R' in n else 'L')
        return k
    boxes={n:s.BoundBox for n,(s,_) in p.items()}
    groups={n:frame(n) for n in p}
    failures=[]
    peak=0.
    checked=reused=0
    for a,b in itertools.combinations(sorted(p),2):
        if not boxes[a].intersect(boxes[b]):continue
        if groups[a]==groups[b] and (a,b) in cache:
            reused+=1
            continue
        checked+=1
        sh,t=p[a][0],p[b][0]
        common=sh.common(t)
        vol=abs(common.Volume) if not common.isNull() else 0.
        if involved(a) or involved(b):cable_tests.append([a,b,vol])
        if not math.isfinite(vol) or vol>1e-3:
            failures.append([a,b,vol])
            log("interference",a,b,vol)
        elif groups[a]==groups[b]:cache.add((a,b))
        peak=max(peak,vol)
    service=capture(mode,lambda n:p[n][0],cable_tests)
    return dict(total_pairs=len(p)*(len(p)-1)//2,occt_checked=checked,rigid_reuse=reused,service=service,
                max_new_overlap_mm3=peak,collisions=failures,passed=not failures and service['passed'])

def mating(p,mode,tree,cache):
    extras=[]
    def add(a,b,group='mount',tol=.5):
        extras.append((a,b,group,tol))
    # Preserve both base interfaces with their new intervening structural parts.
    tree=json.loads(json.dumps(tree))
    for j in tree['joints']:
        side=j['id'][-1]
        if j['id'].startswith('knee_pitch_'):
            j['mate_checks'][0:1]=[['thigh_'+side,j['id']+'_servo_cowl'],[j['id']+'_servo_cowl','drive_'+j['id']]]
        if j['id'].startswith('wheel_'):
            j['mate_checks'][0:1]=[['shank_'+side,'shank_'+side+'_stator_adapter'],['shank_'+side+'_stator_adapter','drive_'+j['id']]]
    for side in 'LR':
        for kind,targets in [('hip',['pelvis_pcb_board1','pelvis','thigh_'+side]),('arm',['torso_pcb_board2','torso','forearm_'+side])]:
            for target in targets:add('loom_'+kind+'_'+side,target,'limb_bus')
        sh='shank_'+side
        th='thigh_'+side
        k='knee_pitch_'+side
        w='wheel_'+side
        for a,b in [(th,th+'_clip'),(th+'_clip',th+'_collector'),(th+'_collector',th+'_wire'),
                    (th+'_wire',sh+'_wire'),(sh+'_collector',sh+'_wire'),
                    (sh,sh+'_clip'),(sh+'_clip',sh+'_collector'),(k+'_idler_bearing',k+'_servo_cowl'),
                    (k+'_idler_bearing',k+'_inner_pivot_pin'),(w+'_hub',w+'_axle'),
                    (w+'_axle',sh+'_bearing'),(sh,sh+'_bearing'),(sh+'_bearing',sh+'_retainer'),
                    (sh+'_fasteners',sh+'_retainer'),(sh+'_fasteners',k+'_output_horn'),(sh,sh+'_fasteners')]:
            add(a,b,'fork_'+side)
    add('pelvis_battery_door','battery_4s1p_lifepo4')
    add('kickstand_inner_pivot_pin','kickstand_pitch_kickstand')
    add('carry_arch','torso_rear_service_shell','handle',.01)
    axes={}
    def cylinders(n,r):
        return [f.Surface for f in p[n][0].Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-r)<.001]
    for j in tree['joints']:
        if j['group']!='arms':continue
        k=j['id']
        side=k[-1]
        for a,b in j['mate_checks']:
            if a=='torso':
                add(a,'shoulder_mount_'+side,k)
                a='shoulder_mount_'+side
            add(a,b,k)
        if k.startswith('gripper'):
            add(k+'_pivot_pin','drive_'+k,k)
            add('forearm_'+side,'grasp_'+side,k)
            add('forearm_'+side,'knuckle_'+side,k,.01)
            for i in (1,2):
                finger=f'finger_{side}_{i}'
                add(finger,finger+'_pad',k)
                add(finger,finger+'_rack',k)
                add(finger+'_rack',k+'_coupler',k)
            gap=p[f'finger_{side}_1_pad'][0].distToShape(p[f'finger_{side}_2_pad'][0])[0]
            axes[k]=dict(gap_mm=gap,passed=abs(gap-pose_angles(mode)[2])<.01)
        else:
            child=j['mate_checks'][-1][-1]
            add('drive_'+k,k+'_cowl',k)
            add('drive_'+k,k+'_pivot_pin',k)
            add(child,k+'_pivot_pin',k)
            add(child,k+'_horn',k)
            add(child,k+'_cap',k)
            ref=cylinders(k+'_linkage_pin',2.)[0]
            def err(c):
                return max((ref.Center-c.Center).cross(ref.Axis).Length,20*ref.Axis.cross(c.Axis).Length)
            errors=[min(err(c) for c in cylinders(k+'_pivot_pin',2.)),
                    min(err(c) for c in cylinders(k+'_horn',2.12))]
            bores=[c for c in cylinders(child,2.18) if err(c)<.02]
            axes[k]=dict(error_mm=max(errors),bores=len(bores),passed=max(errors)<.02 and len(bores)>=2)
    for side in 'LR':
        add('head','head_camera_seat_'+side)
        add('head_camera_seat_'+side,'brow_rgb_'+side)
    # Reuse measured distances only for unchanged rigid copies.
    new=set(neck_pose(mode)[0])
    from knee_service import dynamic
    new.update(n for n in p if dynamic(n) or n.startswith("loom_"))
    if mode==MODES[3]:new.update(read('arm_frames.json')['part_links'])
    def distance(a,b):
        k=leg_frame(a)
        reuse=(k==leg_frame(b) and a not in new and b not in new and
               (k in ('body','kick') or ('_R' in a)==('_R' in b)))
        if reuse and (a,b) in cache:return cache[a,b]
        d=p[a][0].distToShape(p[b][0])[0]
        if reuse:cache[a,b]=d
        return d
    r=v1.check_all_mates(p,tree,'shank',extras,distance)
    r['arm_axes']=axes
    seen={c[k] for c in r['checks'] for k in ['a','b']}
    for i in range(1,7):
        seen.update(f'stewart_{i}_'+s for s in ('linkage_pin','ball_base','nut_base','upper_stud','ball_head','nut_head','tie_rod'))
    r['omitted']=sorted(set(p)-seen-{'test_payload_250g'})
    r['passed']=r['all_passed'] and not r['omitted'] and len(axes)==8 and all(x['passed'] for x in axes.values())
    return r

def scene(p,neutral,mode):
    # Rigid parts share the neutral mesh. Export actual pose-dependent parts.
    folder=OUT/'scenes'/mode
    folder.mkdir(exist_ok=True,parents=True)
    changed=set(neck_pose(mode)[0])
    from knee_service import dynamic
    changed.update(n for n in p if dynamic(n) or n.startswith("loom_"))
    if mode==MODES[3]:changed.update(read('arm_frames.json')['part_links'])
    manifest={}
    for n,(s,c) in p.items():
        if n in changed or n not in neutral:
            path=folder/(n+'.stl')
            s.exportStl(str(path),.16)
            matrix=np.eye(4)
        else:
            path=OUT/'standing_neutral_stl'/(n+'.stl')
            t=s.Placement.multiply(neutral[n][0].Placement.inverse())
            matrix=np.array(t.toMatrix().A).reshape(4,4)
            if (t.multVec(neutral[n][0].Vertexes[0].Point)-s.Vertexes[0].Point).Length>.001:
                raise ValueError('Pose mesh transform '+n)
        manifest[n]=dict(path=path.relative_to(OUT).as_posix(),transform=matrix.tolist(),color_key=c,rgba=cfg.COLORS[c])
    save('scenes/'+mode+'/scene.json',manifest)

def audit():
    tree=json.loads((cfg.ALICE_ROOT/'docs/KINEMATIC_TREE.json').read_text(encoding='utf-8'))
    assert len({j['id'] for j in tree['joints']})==23
    neutral=neutral_parts()
    cache=set()
    distances={}
    results={}
    # A rigid transform preserves topology. Recheck every reconstructed
    # solid, including payload and all replacement arm and neck geometry.
    checked_valid=set()
    assembly=digest(FULL)
    for mode in (MODES[0],MODES[5],MODES[3],MODES[1],MODES[4],MODES[2]):
        log('loading',mode)
        p,sol,pc=setup(mode,neutral)
        rebuilt=set(neck_pose(mode)[0])
        from knee_service import dynamic
        rebuilt.update(n for n in p if dynamic(n) or n.startswith("loom_"))
        if mode==MODES[3]:rebuilt.update(read('arm_frames.json')['part_links'])
        inspect=(set(p)-checked_valid)|rebuilt
        invalid=[n for n in sorted(inspect) if not valid_shape(p[n][0])]
        checked_valid.update(inspect-rebuilt-set(invalid))
        r=dict(invalid=invalid,assembly_sha256=assembly)
        r['balance']=balance(p,pc,mode)
        if mode==MODES[5]:
            r['balance']['lip_ground_mm']=[p['wheel_'+s+'_fender'][0].optimalBoundingBox().ZMin for s in 'LR']
            r['balance']['passed'] &= min(r['balance']['lip_ground_mm'])>0
        r['optics']=optics(p,pc)
        log(mode,r)
        r['mates']=mating(p,mode,tree,distances)
        log('mates',r['mates']['passed'],r['mates']['omitted'],r['mates']['failures'],
            {k:v for k,v in r['mates']['arm_axes'].items() if not v['passed']})
        r['capture']=v1.check_neck(p,sol,pc)
        log('capture',r['capture']['passed'],r['capture']['failures'])
        r['ik_ok']=bool(sol['jacobian_rank']==6 and sol['rod_err_max_mm']<1e-6)
        scene(p,neutral,mode)
        log('scene ready',mode)
        r['clashes']=clashes(p,mode,cache)
        log('interference audit',r['clashes'])
        r['passed']=not r['invalid'] and r['ik_ok'] and all(r[k]['passed'] for k in ('balance','optics','mates','capture','clashes'))
        results[mode]=r
        save('pose_audit.json',results)
        save('interferences.json',{n:r['clashes'] for n,r in results.items()})
    return results

def valid_shape(s):
    return (s.isValid() and s.Volume>0 and s.Solids and
            all(q.isValid() and q.Volume>0 for q in s.Solids))



def files_and_travel():
    import zipfile,xml.etree.ElementTree as ET
    files={}
    for f in [cfg.PELVIS_FCSTD,cfg.TORSO_FCSTD,head.HEAD_SUBASM_FCSTD,head.COMBINED_1B_FCSTD,
              cfg.CAD_DIR/'ALICE_Pass1A_Assembly.FCStd',ARMS,FULL]:
        v=v1.check_fcstd(f)
        with zipfile.ZipFile(f) as zipf:
            gui=ET.fromstring(zipf.read('GuiDocument.xml'))
            v['saved_view']='OrthographicCamera' in gui.find('Camera').get('settings','')
        files[f.name]=v
        log(f.name,v['solid_count'],v['all_valid'],v['saved_view'])
    neutral=neutral_parts()
    crown=v1.check_crown(neutral,ik.solve_stewart_ik(),stance(MODES[0]))
    travel={}
    for gap in [15,40,65]:
        pieces=hand(gap)
        cmd=pieces['finger_S_1_pad'][0].distToShape(pieces['finger_S_2_pad'][0])[0]
        checks=v1.check_interferences(pieces,'jaw '+str(gap))
        engagement=[pieces['gripper_S_coupler'][0].distToShape(pieces[f'finger_S_{i}_rack'][0])[0] for i in [1,2]]
        travel[gap]=dict(measured_mm=cmd,rack_gaps_mm=engagement,clashes=checks,
                         passed=bool(abs(cmd-gap)<.01 and max(engagement)<=.5 and checks['passed']))
        log('jaw',gap,travel[gap])
    # A level wrist at the straight handoff configuration meets the support
    # plane before any other forearm part. Test both actual mirrored chains.
    extended=pair(MODES[3])
    links=read('arm_frames.json')['part_links']
    heels={}
    for side in 'LR':
        name='knuckle_'+side
        heel=extended[name][0]
        wrist={n:s for n,(s,_) in extended.items() if links[n] in ('forearm_'+side,'jaw_'+side+'_1','jaw_'+side+'_2')}
        z=heel.optimalBoundingBox().ZMin
        plane=Part.makePlane(185,385,V(125,-192,z))
        clear=min(s.optimalBoundingBox().ZMin-z for n,s in wrist.items() if n!=name)
        footprint=plane.common(heel).Area
        heels[side]=dict(clearance_mm=clear,footprint_mm2=footprint,passed=bool(clear>3.9 and footprint>200))
    log('heel contacts',heels)
    r=dict(files=files,assembly_sha256=digest(FULL),aperture=travel,crown_covered=crown,wrist_contact=heels,
           passed=bool(crown and all(v['all_valid'] and v['solid_count'] for v in files.values())
             and files[FULL.name]['saved_view'] and files[ARMS.name]['saved_view']
             and all(v['passed'] for v in travel.values()) and all(v['passed'] for v in heels.values())))
    save('file_audit.json',r)
    log('file and travel checks',r['passed'])
    return r



def digest(path):
    with open(path,'rb') as file:
        return hashlib.file_digest(file,'sha256').hexdigest()

def summarize():
    modes=read('pose_audit.json')
    files=read('file_audit.json')
    mass=read('mass_report.json')
    sim=read('physics_smoke.json')
    fem=read('fem_stress_report.json')
    jobs=read('slicer_receipts.json')
    leg=read('leg_geometry.json')
    tests=read('spec_tests.json')
    exports=read('leg_exports.json')
    old=json.loads((cfg.CAD_DIR/'leg_baseline.json').read_text())
    revision=digest(FULL)
    prior=[read('../'+name+'_verification_report.json') for name in ['pass1a','pass1b_part1']]
    tree=json.loads((cfg.ALICE_ROOT/'docs/KINEMATIC_TREE.json').read_text(encoding='utf-8'))
    passed={}
    passed['previous_stages']=all(r['overall_pass'] for r in prior)
    passed['leg_exports']=(exports['passed'] and len(exports['links'])==6
          and exports['urdf_sha256']==digest(cfg.ALICE_ROOT/'simulation/alice_23dof.urdf')
          and exports['mjcf_sha256']==digest(cfg.ALICE_ROOT/'rl_training/alice_23dof.xml')
          and exports['mass_sha256']==digest(OUT/'mass_report.json'))
    passed['files_and_jaws']=files['passed'] and set(files['aperture'])=={'15','40','65'}
    passed['six_poses']=set(modes)==set(MODES) and all(m['assembly_sha256']==revision for m in modes.values())
    passed['leg_geometry']=(leg['passed'] and leg['assembly_sha256']==files['assembly_sha256']==revision
                            and leg['camera']==saved_camera() and set(leg['sides'])=={'L','R'}
                            and all(v['passed'] for v in leg['sides'].values()))
    passed['spec_tests']=(tests['passed'] and tests['tests']==18 and
                          tests['suite_sha256']==digest(cfg.ALICE_ROOT/'test_alice_spec.py'))
    passed['23_drives']=sim['nu']==sim['urdf_dofs']==23 and set(sim['driven_joints'])=={j['id'] for j in tree['joints']}
    passed['mass_limit']=mass['total_mass_kg']<=5.50 and abs(mass['total_mass_kg']-sim['mass_kg'])<1e-9
    passed['mesh_coverage']=len(mass['parts'])==files['files'][FULL.name]['solid_count']==sim['colored_mesh_count']
    passed['orca_receipts']=(set(jobs)=={n for n,a in mass['parts'].items() if a['source']=='OrcaSlicer G-code'}
            and len(jobs)==mass['print_count'] and abs(sum(v['mass_g'] for v in jobs.values())-mass['print_g'])<1e-6
            and all(digest(cfg.ALICE_ROOT/r['gcode'])==r['gcode_sha256']
                    and digest(OUT/'standing_neutral_stl'/(n+'.stl'))==r['assembly_mesh_sha256']
                    and digest(OUT/('print_xy' if 'print_orientation' in r else 'standing_neutral_stl')/(n+'.stl'))==r['mesh_sha256']
                    and abs(r['mass_g']-mass['parts'][n]['base_mass_g'])<1e-6 for n,r in jobs.items()))
    passed['simulation']=(sim['passed'] and sim['mass_parity'] and sim['preserved_origins']==len(old['joints'])
                          and sim['unchanged_frames']==len(old['joints'])-2 and sim['reindexed_axes']==['antenna_L','antenna_R']
                          and sim['fork_and_guard_geoms']==30 and len(sim['tests'])==2
                          and {r['pose'] for r in sim['tests']}==set(MODES[:2])
                          and all(r['ticks']==200 and r['finite'] and not r['warnings'] and r['passed'] for r in sim['tests']))
    passed['static_fem']=(fem['passed'] and {r['component'] for r in fem['cases']}=={'shoulder','carry','tibia','knee'}
                   and abs(fem['robot_kg']-mass['total_mass_kg'])<1e-9
                   and all(r['safety_factor']>=r['required_safety_factor'] and r['peak_displacement_mm']<=2
                           and (r['component'] not in ('knee','tibia') or
                                (r['vertical_N']==120 and r['lateral_N']==20 and r['safety_factor']>=3))
                           and digest(cfg.CACHE_ROOT/'fem'/(r['component']+'.step'))==r['step_sha256']
                           and (cfg.ALICE_ROOT/r['result']).stat().st_size>0 for r in fem['cases']))
    details={}
    for n,r in modes.items():
        ends=r['capture']['joints']
        checks=r['mates']['checks']
        passed[n]=(r['passed'] and len(ends)==12 and not r['invalid'] and not r['mates']['omitted']
                   and all(e['center_error_mm']<=.02 and max(e['seat_gaps_mm'].values())<=.01 for e in ends.values())
                   and all(c['passed'] and c['min_distance_mm']<=.5 for c in checks)
                   and r['clashes']['max_new_overlap_mm3']<=.001 and r['optics']['fov_deg']>=354
                   and len(r['optics']['tof_blocked'])==4 and not any(r['optics']['tof_blocked'].values()))
        details[n]=dict(**r['balance'],fov_deg=r['optics']['fov_deg'],mating_checks=len(checks),
                        heim_ends=len(ends),collisions=r['clashes']['collisions'])
        details[n]['passed']=passed[n]
    pictures=['alice_full_hero_front.png','alice_full_hero_rear.png','alice_gripper_closeup.png',
              'alice_6_life_modes_sheet.png','alice_left_leg_closeup.png','alice_straddle_fork.png']
    passed['images']=all((OUT/n).is_file() and (OUT/n).stat().st_size>1024 and
                         (OUT/n).stat().st_mtime>=FULL.stat().st_mtime for n in pictures)
    sf={r['component']:r['safety_factor'] for r in fem['cases']}
    delta=mass['leg_revision']
    comparison={'Combined legs (g)':(delta['baseline_g'],delta['combined_mass_g']),
                'Robot (kg)':(old['mass_kg'],mass['total_mass_kg']),
                'Knee SF':(old['safety_factors'].get('knee'),sf['knee']),
                'Tibia SF':(old['safety_factors']['tibia'],sf['tibia']),
                'Guard gap (mm)':(old['fender_nominal_gap_mm'],min(s['fender_radial_mm'] for s in leg['sides'].values())),
                'Fold height (mm)':(old['fold_mm'],details[MODES[5]]['height_mm'])}
    status='VIRTUAL_VERIFIED_REVIEW_REQUIRED' if all(passed.values()) else 'VIRTUAL_CHECKS_INCOMPLETE'
    report=dict(status=status,checks=passed,dof=sim['nu'],assembly_sha256=digest(FULL),
        physical_bench_mass_qualification='pending',mass_source='datasheet_estimate_pending_bench_scale',
        mass_kg=mass['total_mass_kg'],filament_g=mass['print_g'],slice_jobs=len(jobs),poses=details,
        max_common_mm3=max(r['clashes']['max_new_overlap_mm3'] for r in modes.values()),
        revision='double_shear_fork',static_safety_factors=sf,comparison_old_new=comparison,
        simulation_ticks=sum(r['ticks'] for r in sim['tests']),spec_tests=tests['tests'],
        max_contact_N=max(t['peak_contact_N'] for t in sim['tests']),
        leg_geometry=leg['sides'],reference_handoff_deg=leg['lean_deg'],
        collisions_over_tolerance=sum(len(r['collisions']) for r in details.values()),
        review_images=pictures,source_reports=['file_audit.json','pose_audit.json','mass_report.json','slicer_receipts.json',
            'leg_geometry.json','leg_exports.json','spec_tests.json','fem_stress_report.json','physics_smoke.json'],
        review_required=[
            'Weigh purchased parts and the as-built robot. Recompute balance after wiring and weighing. Printed mass uses one density and geometric mass distribution.',
            'One 250 g payload at a time, either hand. Validate pad friction, gear backlash, motor heating, grip force and floor recovery on hardware.',
            'Discrete postures and local jaw travel checks. No continuous motion, impact or stair ascent qualification.',
            'LiDAR assumes transmission through the optical band. Confirm the narrow angular margin and all cliff sensor fields on hardware.',
            'Park margin uses a latched stand and compliant foot pads. PD holds test numerical stability for 0.4 seconds. Actual zero-power parking and closed-loop balance require bench testing.',
            'Static equivalent loads on idealized PLA-CF solids. Confirm bonded housing seams, harness retention, actual gearbox loads, infill, layer adhesion, printed tolerances, fatigue and fixtures before physical loading.'])
    save('gate1_status.json',report)
    log(f'{"Metric":22} {"Old":>10} {"New":>10}')
    for key,(before,after) in comparison.items():
        first='N/A' if before is None else f'{before:.3f}'
        log(f'{key:22} {first:>10} {after:10.3f}')
    log(status,[n for n,x in passed.items() if not x])
    if not all(passed.values()):sys.exit(2)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--files',action='store_true',help='Check FCStd files and opposed rack travel')
    group.add_argument('--audit',action='store_true',help='Check all six poses and write scene manifests')
    group.add_argument('--finalize',action='store_true',help='Aggregate reports after rendering')
    args=parser.parse_args()
    if args.files:
        files_and_travel()
    elif args.audit:
        audit()
    elif args.finalize:
        summarize()
    else:
        files_and_travel()
        audit()
        summarize()
