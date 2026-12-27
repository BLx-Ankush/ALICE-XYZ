"""Reconcile test evidence against the specific staged images and both release manifests."""
from pathlib import Path
import gzip,hashlib,json,re,sys
F=Path(__file__).resolve().parent
R=F.parent
E=F/'exports'
sys.path.insert(0,str(R))

sys.path.insert(0,str(F/'tests'))
import pin_contract
from alice_paths import CACHE_ROOT
if not __debug__:raise SystemExit("Do not disable assertions")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8-sig'))
def dump(name,obj):
    dest=E/(name+'.json')
    tmp=CACHE_ROOT/'g3'/(name+'.json')
    tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n',encoding='utf8')
    tmp.replace(dest)
def check(items,root=R):
    bad=[k for k,v in items.items() if not (root/k).is_file() or sha(root/k)!=v]
    if bad:raise ValueError('Evidence mismatch '+repr(bad))
    return len(items)
def integrity():
    result={}
    for name,path,size,digest in (
        ('gate1','cad/exports/gate1_final/release_sha256.json',361,'4030edaf6f4826644bea49188742ce2a289552bb74ffefbaff9d5d8f4dd1d3a5'),
        ('gate2','pcb/exports/gate2_sha256.json',257,'8b93226f4c0fe66210cc80425c291e7195927883b7237d78650131a89ed51a6e')):
        p=R/path
        assert sha(p)==digest
        assert check(read(p))==size
        result[name]=dict(verified=size,manifest_sha256=digest)
    return result
def fold_check():
    env=R/'rl_training/envs'
    result=read(env/'fold_results.json')
    assert result['source_sha256']==sha(env/'fold.py')
    assert result['mjcf_sha256']==sha(env.parent/'alice_23dof.xml')
    assert result['audit_sha256']==sha(R/'cad/exports/gate1_final/gate1_zero_gap_freeze_audit.json')
    assert result['passed'] and result['gravity_m_s2'][2]<-9 and result['ticks']>=2500
    assert result['warnings']==result['self_collisions']==0 and result['tested_pairs_per_tick']>0
    assert result['folded_z_height_mm']<=340 and result['settled_span_mm']<.1
    assert abs(result['wheel_tangent_height_mm']-result['CAD_mm'])<.1
    assert all(abs(result['knee_lower_rad'][k]-result['settled_knee_rad'][k])<.0001 for k in 'LR')
    return result

def lock_files():
    paths=[R/name for name in ['Open_Gate3_Harness_Lab.bat','Test_Gate3_MuJoCo_Modes.bat','rl_training/demo_gate3_modes.py']]
    for folder in (F,R/'rl_training/envs'):
        for p in folder.rglob('*'):
            if (p.is_file() and not any(part.startswith('.') for part in p.relative_to(folder).parts)
                and p.name!='gate3_sha256.json' and p.suffix in
                '.md .py .json .csv .ini .cpp .c .h .toml .yaml .log .gz .wasm .html'.split()):
                paths.append(p)
    return {p.relative_to(R).as_posix():sha(p) for p in sorted(paths)}

def verify_lock():
    locked=read(E/'gate3_sha256.json')
    assert locked==lock_files() and check(locked)>0
    assert integrity()==read(E/'gate3_status.json')['integrity']
    print(len(locked),'Gate 3 files verified, 361 + 257 frozen inputs unchanged')

def live(n):
    folder=F/'wokwi'/n
    d=read(folder/'evidence.json')
    check(d['sha256'])
    assert sha(folder/'serial.log')==d['serial_sha256']
    trace=d['logic_analyzer']
    assert sha(folder/'trace.vcd.gz')==trace['sha256']
    # Re-decode the compressed capture independently of the CLI transcript.
    import importlib.util
    spec=importlib.util.spec_from_file_location('gate3_trace',F/'wokwi/trace.py')
    tr=importlib.util.module_from_spec(spec);spec.loader.exec_module(tr)
    path=CACHE_ROOT/'g3'/(n+'_recheck.vcd')
    path.write_bytes(gzip.decompress((folder/'trace.vcd.gz').read_bytes()))
    assert tr.analyze(path,n)=={k:v for k,v in trace.items() if k!='sha256'}
    log=(folder/'serial.log').read_text()
    alloc=re.search(r'ALLOCATIONS=(\d+)',log)
    rate=500 if n=='pelvis' else 100
    d.update(probe='PROBE=1' in log,tick_allocations=int(alloc[1]) if alloc else None,
             average_rate_within_1pct=abs(d.get('frequency_hz',0)-rate)<rate*.01,
             nominal_period_us=1000000//rate)
    if n=='pelvis':
        d['within_two_periods']=max(trace['frame_to_brakes_us']+trace['pickup_to_brakes_us'])<=4000
        optical,stop=trace['optics'],trace['cliff_stop']
        assert optical['frame_us']==16700 and optical['phase_us']==8350 and optical['max_clock_error_us']<1
        assert 16700<=optical['full_drop_frame_us']<=33400 and min(trace['frame_to_brakes_us'])>0
        assert stop['pipeline_us']<=45000 and stop['brakes_held'] and stop['residual_m_s']==0
        assert stop['wheel_margin_mm']>0 and d['chip_stop']['zero_speed'] and d['missed']==0
        assert trace['kickstand_requested'] and trace['torque_disabled']
        assert abs(stop['wheel_margin_mm']-d['chip_stop']['margin_mm'])<.7
    else:d['load_stop']='LOAD SOFT STOP' in log
    d['accepted']=all([d['virtual_pass'],d['average_rate_within_1pct'],d['probe'],d['tick_allocations']==0,
                       d.get('load_stop',True),d.get('within_two_periods',True)])
    return d
def main():
    (CACHE_ROOT/'g3').mkdir(exist_ok=True,parents=True)
    import subprocess
    protected=['.env','firmware/.env','firmware/wokwi/.env']
    ignored=subprocess.check_output(['git','check-ignore',*protected],cwd=R,text=True).splitlines()
    assert ignored==protected and not subprocess.check_output(['git','ls-files','--','.env','**/.env'],cwd=R)
    integ=integrity()
    pins=pin_contract.run()
    from alice_paths import build_env
    spec=subprocess.run([sys.executable,'-B','-S','test_alice_spec.py'],cwd=R,env=build_env(),capture_output=True,text=True)
    assert not spec.returncode and 'Ran 18 tests' in spec.stderr and 'OK' in spec.stderr,spec.stderr
    stages=[F/'shared_protocol',F/'pelvis_spine_fw',F/'torso_spine_fw',F/'tests']
    source={p.relative_to(R).as_posix():sha(p) for folder in stages for p in sorted(folder.rglob('*')) if p.suffix in ('.h','.cpp','.ini','.py')}
    for f in ['build.py','verify_gate3.py','wokwi/verify.py','wokwi/trace.py']:
        source['firmware/'+f]=sha(F/f)
    builds={}
    for target in ('pelvis','torso','pelvis_wokwi','torso_wokwi'):
        b=read(E/(target+'_build.json'))
        assert check(b['sha256'],CACHE_ROOT/'platformio/build'/target)==2
        assert check(b['sources'])>3 and b['exit']==b['warnings']==b['errors']==0
        builds[target]=b
    envs=R/'rl_training/envs'
    rl=read(envs/'verification.json')
    assert rl['integrity_start']==rl['integrity_end']==integ
    check(rl['source_hashes'],envs)
    assert len(rl['sb3'])==3 and all(v['check_env'] for v in rl['sb3'].values())
    a=rl['acquisition']
    assert (a['frame_us'],a['phase_us'],a['imu_us'],a['zones'],a['quorum'])==(16700,8350,2000,16,4)
    for k in ['front','rear','front_80mm','rear_80mm']:
        case=rl['pit'][k]
        assert case['axle_margin_mm']>0 and case['time_to_braking_torque_upper_bound_ms']<=a['budget_ms']
        assert case['settled_max_abs_speed_m_s']<.0001 and case['settled_drift_mm']<.05
    demo=read(E/'mode_results.json')
    assert demo['passed'] and len(demo['modes'])==5 and sha(envs.parent/'demo_gate3_modes.py')==demo['source_sha256']
    policy=read(envs/'policy_results.json')
    check(policy['input_sha256'])
    nat=read(E/'native.json')
    assert sha(E/'can_replay.csv')==nat['can_replay']['trace_sha256']
    assert nat['can_replay']['stats']['crc_rejected']==20 and nat['can_replay']['stats']['stale']>0
    trials={n:live(n) for n in ['pelvis','torso']}
    folds=fold_check()
    ok=pins['passed'] and all(b['pass'] for b in builds.values()) and all(d['accepted'] for d in trials.values()) and rl['passed'] and policy['passed'] and nat['passed'] and nat['max_error_rad']<.0001
    holds=[
        'Bench qualification required for VL53L5CX FoV, module orientation, address sequencing, phase drift, I2C throughput, wheel friction, balance and brake lag. The fixture returns normalized zones.',
        'Wokwi uses a longitudinal brake model without tipping. The firmware overspeed veto uses its command cap. The MuJoCo veto uses the theoretical braking bound. MuJoCo uses active balance recovery. The 0.35 m/s command requires full modeled view. The 80 mm view uses a 0.15 m/s command.',
        'Carry assumes a stabilizing moment and non-deforming cable visuals. Physical carry lock, gripper offsets, passive park detents and standby below 2 W are unverified.',
        'Hardware actuation stays inhibited. Stand support is emulated. No zero-watt holding or power, SoC, motor and sensor calibration measurements.',
        'The virtual CAN and mic stimuli exercise firmware decoding and synthesized channel timing. TWAI wire arbitration, four real microphones, speaker output and owner identification remain unverified.',
        'Gate 2 physical holds remain active. No physical flashing or load tests.']
    scope='Virtual only. Bare-board outputs inhibited. No physical measurements.'
    report=dict(scope=scope,integrity=integ,pinout_check=pins,spec_tests_passed=18,source_sha256=source,builds=builds,native=nat,wokwi=trials,fold=folds,sim=rl,host_policies=policy,demo=demo,hardware_holds=holds,virtual_holds=[] if ok else ["Verification failed"])
    dump('gate3_verification_report',report)
    state=dict(status='HOLD' if not ok else 'VIRTUAL_VERIFIED_READY_FOR_GATE4',gate3_complete=ok,hardware_release=False,physical_flash=False,
               integrity=integ,spec_tests_passed=18,pinouts_verified=pins['passed'],automated_checks_pass=ok,builds={k:v['pass'] for k,v in builds.items()},
               wokwi={k:v['accepted'] for k,v in trials.items()},sb3={k:v['check_env'] for k,v in rl['sb3'].items()},
               ik_max_rad=nat['max_error_rad'],fold=folds,virtual_holds=report['virtual_holds'],hardware_holds=holds,report_sha256=sha(E/'gate3_verification_report.json'))
    state.update(env_ignored=True,acquisition=a,cliff_runs=rl['pit'],chip_stop=trials['pelvis']['chip_stop'],
                 demo_modes=list(demo['modes']),mujoco_regressions_passed=rl['tests'])
    state['metrics']={}
    for role,d in trials.items():
        state['metrics'][role]={k:d[k] for k in ['frequency_hz','max_interval_us','tick_allocations','latency_us','logic_analyzer']}
    assert integrity()==integ
    dump('gate3_status',state)
    if ok:
        from build_gate3_dashboard import generate,HTML
        HTML.write_bytes(generate(report,state).encode())
        dump('gate3_sha256',lock_files())
        verify_lock()
    print(state['status'],state['wokwi'],folds['folded_z_height_mm'])
    return ok
if __name__=='__main__':
    if sys.argv[1:]==['--check']:verify_lock()
    elif len(sys.argv)==1:
        try:
            sys.exit(not main())
        except Exception as exc:
            dump('gate3_status',dict(status='HOLD',gate3_complete=False,hardware_release=False,
                physical_flash=False,reason=type(exc).__name__+' during verification'))
            raise
    else:raise SystemExit('Usage: verify_gate3.py [--check]')
