"""Rebuild the Gate 1 evidence on the ALICE workstation with Studio Python -B."""
from pathlib import Path
import os
import sys
import subprocess
import json
import re
import hashlib

CAD=Path(__file__).resolve().parent
ROOT=CAD.parent
sys.path.insert(0,str(ROOT))
from alice_paths import build_env, STUDIO_VENV_PYTHON as PY
FC=Path('C:/Program Files/FreeCAD 26.3/bin/python.exe')
CACHE=ROOT/'.cache'
REPORT=CAD/'exports/gate1_final/gate1_status.json'

def contracts():
    result=subprocess.run([str(PY),'-B','-S','test_alice_spec.py'],env=build_env(),cwd=ROOT,
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace')
    print(result.stdout,flush=True)
    counts=re.findall(r'Ran (\d+) tests? in',result.stdout)
    count=int(counts[-1]) if counts else 0
    ok=result.returncode==0 and count==18 and not re.search(r'FAILED|skipped=|expected failures=',result.stdout)
    receipt=dict(passed=ok,tests=count,returncode=result.returncode,
                 suite_sha256=hashlib.sha256((ROOT/'test_alice_spec.py').read_bytes()).hexdigest())
    REPORT.with_name('spec_tests.json').write_text(json.dumps(receipt,indent=2))
    if not ok:
        raise SystemExit('Spec suite did not complete cleanly')


def run():
    (CACHE/'gate1').mkdir(parents=True,exist_ok=True)
    REPORT.parent.mkdir(parents=True,exist_ok=True)
    env=build_env()
    env.update(FREECAD_USER_HOME=str(CACHE/'freecad'), PYTHONUTF8='1', PYTHONDONTWRITEBYTECODE='1',
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', VTK_SMP_MAX_THREADS='1')
    jobs=[
        (PY,'cad/run_gate1.py','--contracts'),
        (FC,'cad/build_pass1b_arms.py'),
        (PY,'cad/slice_alice.py'),
        (PY,'cad/fem/run_alice_fem.py'),
        (PY,'cad/export_alice_kinematics.py'),
        (PY,'cad/verify_leg_exports.py'),
        (FC,'cad/verify_full_alice_gate1.py','--files'),
        (FC,'cad/verify_leg_fork.py'),
        (FC,'cad/verify_full_alice_gate1.py','--audit'),
        (FC,'cad/render_gate1.py'),
        (FC,'cad/verify_full_alice_gate1.py','--finalize')]
    for i,(exe,*args) in enumerate(jobs):
        print(i+1,len(jobs),*args,flush=True)
        REPORT.write_text(json.dumps(dict(status='VIRTUAL_CHECKS_INCOMPLETE',stage=args,
                                          physical_bench_mass_qualification='pending'),indent=2))
        subprocess.run([str(exe),'-B',*args],env=env,cwd=ROOT,check=True)


if __name__=='__main__':
    if sys.argv[1:]==['--contracts']:
        contracts()
    else:
        run()
