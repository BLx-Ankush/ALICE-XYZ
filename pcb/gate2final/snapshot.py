"""Copy once, never overwrite a historical revision. All keys are workspace relative."""
from pathlib import Path
import hashlib,shutil,json
ROOT=Path(__file__).resolve().parents[2]
D=ROOT/'pcb'
E=D/'exports'
A=D/'pelvis_power_board/archive_revB'
B=D/'torso_expression_board/archive_revA'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(f):return json.loads(f.read_text(encoding='utf-8-sig'))
def validate(base,m):
    bad=[k for k,h in m.items() if not (base/k).is_file() or sha(base/k)!=h]
    if bad:raise ValueError(bad)
    return len(m)
def freeze(d,name,count):
    manifest=d/'manifest.json'
    if manifest.exists():return validate(d,read(manifest))
    src=E/(name+'.json')
    m=read(src)['sha256']
    assert validate(ROOT,m)==count
    m[src.relative_to(ROOT).as_posix()]=sha(src)
    for k,h in m.items():
        f=d/k
        assert f.resolve().is_relative_to(d.resolve())
        f.parent.mkdir(exist_ok=True,parents=True)
        if f.exists():assert sha(f)==h
        else:shutil.copyfile(ROOT/k,f)
    validate(d,m)
    manifest.write_text(json.dumps(m,indent=2))
    return len(m)
def verify():
    m=ROOT/'cad/exports/gate1_final/release_sha256.json'
    assert sha(m)=='4030edaf6f4826644bea49188742ce2a289552bb74ffefbaff9d5d8f4dd1d3a5'
    lock=read(Path(__file__).with_name('protected.json'))
    validate(ROOT,lock)
    n=validate(ROOT,read(m))
    assert n==361
    return dict(gate1=n,head_crown=len(lock)-2,revB1=validate(A,read(A/'manifest.json')),revA2=validate(B,read(B/'manifest.json')))
if __name__=='__main__':
    print(freeze(A,'gate2a_status',65),freeze(B,'gate2_complete_status',119))
    dest=Path(__file__).with_name('protected.json')
    if not dest.exists():
        fs=[x for x in (D/'head_satellite_board').rglob('*') if x.is_file()]+list(E.glob('board3_*'))+[A/'manifest.json',B/'manifest.json']
        dest.write_text(json.dumps({f.relative_to(ROOT).as_posix():sha(f) for f in fs},indent=2))
    print(verify())

