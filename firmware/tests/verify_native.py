"""Compile the same pure headers used on both MCUs. Test the IK in radians against CAD."""
from pathlib import Path
import sys,subprocess,hashlib,json,shutil
import numpy as np
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root))
from alice_paths import build_env,CACHE_ROOT
from cad.stewart_ik import solve_stewart_ik
def verify():
    work=CACHE_ROOT/'g3'
    work.mkdir(exist_ok=True,parents=True)
    zig=shutil.which('zig') or CACHE_ROOT/'board1/vendor/ziglang/zig.exe'
    env=dict(build_env(),ZIG_GLOBAL_CACHE_DIR=str(work/'zg'),ZIG_LOCAL_CACHE_DIR=str(work/'zl'))
    native=work/'native.exe'
    subprocess.run([zig,'cc','-x','c++','-std=c++17','-Wall','-Wextra','-Werror','-O2','-Ifirmware/shared_protocol','firmware/tests/native.cpp','-o',native],cwd=root,env=env,check=True)
    rng=np.random.default_rng(63023)
    cases=np.vstack((np.zeros(6),[0,0,-18,0,0,0],rng.uniform(-1,1,(512,6))*[3,3,4,.08,.08,.12]))
    poses=[];expected=[]
    for x in cases:
        try: q=solve_stewart_ik(*x[:3],*np.degrees(x[3:]))
        except ValueError:continue
        poses.append(x);expected.append(np.radians(q['alphas_deg']))
    inputs=''.join(' '.join(map(str,x))+'\n' for x in poses)
    res=subprocess.run([native],cwd=work,env=env,text=True,input=inputs,capture_output=True,check=True,timeout=20)
    assert res.stdout.splitlines()[0]=='PASS'
    got=np.loadtxt(res.stdout.splitlines()[1:])
    error=float(np.abs(got-expected).max())
    assert len(got)==len(poses)>=500 and error<1e-4
    out=dict(compiler=str(zig.name if isinstance(zig,Path) else zig),flags='-O2 -Wall -Wextra -Werror, assertions enabled',seed=63023,ik_cases=len(got),max_error_rad=error,reference='cad/stewart_ik.py alphas_deg rounded to 0.001 degrees',
             checks=['401 signed speed bounds, invalid speed, 4/16 zone quorum and invalid zone','front and rear veto at >35 mm','absent range','airborne and roll','link loss','follow with known owner, unknown or stale owner hold, corridor veto, folded command, hungry and park priority','clock rollover','signed battery integration','parking priority over fold and hungry','rest and loaded boundaries','nonfinite IMU','CAN CRC, sequence wrap and stale replay','unreachable IK','10000 bounded policy evaluations','stereo cross-correlation','pet, voice, hungry, sleep, overload','LD19 CRC and ground rejection'],passed=True)
    paired=work/'paired.exe'
    subprocess.run([zig,'cc','-x','c++','-std=c++17','-Wall','-Wextra','-Werror','-O2','-Ifirmware/shared_protocol','firmware/tests/paired.cpp','-o',paired],cwd=root,env=env,check=True)
    trace=subprocess.run([paired],cwd=work,env=env,text=True,capture_output=True,timeout=20)
    if trace.returncode:raise RuntimeError(trace.stderr)
    csv=root/'firmware/exports/can_replay.csv'
    csv.write_text(trace.stdout,encoding='ascii')
    assert len(trace.stdout.splitlines())==401
    out['can_replay']=dict(scope="Host paired 4 s protocol replay, identified owner-track input fixture, no physical TWAI",ticks=2000,upper_ticks=400,
        stats={k:int(v) for k,v in [s.split('=') for s in trace.stderr.split()]},trace_sha256=hashlib.sha256(csv.read_bytes()).hexdigest())
    (root/'firmware/exports/native.json').write_text(json.dumps(out,indent=2))
    print(out)
if __name__=='__main__':verify()
