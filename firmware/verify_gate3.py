"""Reconcile test evidence against the specific staged images and both release manifests."""
from pathlib import Path
import gzip,hashlib,json,math,re,sys,xml.etree.ElementTree as ET
F=Path(__file__).resolve().parent
R=F.parent
E=F/'exports'
sys.path.insert(0,str(R))
from cad import pass1a_config as base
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
    poses=base.build_poses()
    start,end=poses['standing_roam'],poses['fold_to_carry']
    tree=ET.parse(R/'rl_training/alice_23dof.xml')
    result={}
    for side in 'LR':
        q='q_knee_'+side
        target=math.remainder(math.radians(end[q]-start[q]),2*math.pi)
        lo,hi=map(float,tree.find(f".//joint[@name='knee_pitch_{side}']").get('range').split())
        command=max(lo,min(hi,target))
        axle=base.forward_leg_fk(end['q_hip_'+side],start[q]+math.degrees(command))[1]
        dz=base.R_WHEEL-axle[1]-end['hip_z']
        result[side]=dict(needed_rad=target,lower_limit_rad=lo,limited_rad=command,hip_height_difference_mm=dz,reachable=lo<=target<=hi)
    height=read(R/'cad/exports/gate1_final/pose_audit.json')['fold_to_carry_pod']['balance']['height_mm']
    return dict(knees=result,gate1_CAD_mm=height,estimated_mm_at_limited_travel=height+dz,
        method='FK at CAD fold hip angle with wheel tangent to a flat floor, unchanged upper pose. Estimate only. Lock, support and pack draw have no physical feedback in this verification.')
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
        d['within_two_periods']=max(trace['cliff_to_brakes_us']+trace['pickup_to_brakes_us'])<=4000
    else:d['load_stop']='LOAD SOFT STOP' in log
    d['accepted']=all([d['virtual_pass'],d['average_rate_within_1pct'],d['probe'],d['tick_allocations']==0,
                       d.get('load_stop',True),d.get('within_two_periods',True)])
    return d
def main():
    integ=integrity()
    pins=pin_contract.run()
    import subprocess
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
        builds[target]=b
    envs=R/'rl_training/envs'
    rl=read(envs/'verification.json')
    assert rl['integrity_start']==rl['integrity_end']==integ
    check(rl['source_hashes'],envs)
    policy=read(envs/'policy_results.json')
    check(policy['input_sha256'])
    nat=read(E/'native.json')
    assert sha(E/'can_replay.csv')==nat['can_replay']['trace_sha256']
    assert nat['can_replay']['stats']['crc_rejected']==20 and nat['can_replay']['stats']['stale']>0
    trials={n:live(n) for n in ['pelvis','torso']}
    folds=fold_check()
    ok=all(b['pass'] for b in builds.values()) and all(d['accepted'] for d in trials.values()) and rl['passed'] and policy['passed'] and nat['passed'] and nat['max_error_rad']<.0001
    holds=[
        'The frozen CAD fold knee delta lies outside both frozen MJCF limits. Carry lock and standby below 2 W remain unproved.',
        'The VL53L1X build uses 20 ms ranging. Injected ranges test reaction only. Real acquisition cannot satisfy the 10 ms end-to-end target in this configuration.',
        'Hardware actuation stays inhibited. Stand support is emulated. No zero-watt holding or power, SoC, motor and sensor calibration measurements.',
        'The virtual CAN and mic stimuli exercise firmware decoding and synthesized channel timing. TWAI wire arbitration, four real microphones, speaker output and owner identification remain unverified.',
        'Gate 2 physical holds remain active. No physical flashing or load tests.']
    scope='Virtual only. Bare-board outputs inhibited. No physical measurements.'
    report=dict(scope=scope,integrity=integ,pinout_check=pins,spec_tests_passed=18,source_sha256=source,builds=builds,native=nat,wokwi=trials,fold=folds,sim=rl,host_policies=policy,holds=holds)
    dump('gate3_verification_report',report)
    state=dict(status='HOLD' if not ok else 'VIRTUAL_TESTS_PASSED_WITH_HOLDS',gate3_complete=False,hardware_release=False,physical_flash=False,
               integrity=integ,spec_tests_passed=18,pinouts_verified=pins['passed'],automated_checks_pass=ok,builds={k:v['pass'] for k,v in builds.items()},
               wokwi={k:v['accepted'] for k,v in trials.items()},sb3={k:v['check_env'] for k,v in rl['sb3'].items()},
               ik_max_rad=nat['max_error_rad'],fold=folds,holds=holds,report_sha256=sha(E/'gate3_verification_report.json'))
    state['metrics']={}
    for role,d in trials.items():
        state['metrics'][role]={k:d[k] for k in ['frequency_hz','max_interval_us','tick_allocations','latency_us','logic_analyzer']}
    assert integrity()==integ
    dump('gate3_status',state)
    print(state['status'],state['wokwi'],folds)
    return ok
if __name__=='__main__':sys.exit(not main())
