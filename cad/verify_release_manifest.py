"""Final read-back of Gate 1 artifacts. Run with Studio Python and -B."""
from pathlib import Path
import csv,hashlib,itertools,json,math,xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
folder=root/'cad/exports/gate1_final'
def read(path):return json.loads(path.read_text(encoding='utf-8-sig'))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
release=read(folder/'gate1_status.json')
ledger=read(folder/'gate1_zero_gap_freeze_audit.json')
assert ledger['FREEZE_READY_FOR_GATE2'] is True and release['FREEZE_READY_FOR_GATE2'] is True
assert release['precision_checks']==ledger['checks'] and release['precision_summary']==ledger['summary']
assert not ledger['summary']['open'] and all(ledger['checks'].values()) and all(release['checks'].values())
src=root/'cad/ALICE_Full_23DOF_Assembly.FCStd'
assert ledger['assembly_sha256']==release['assembly_sha256']==sha(src)
sync=ledger['sync']
assets={src,root/'simulation/alice_23dof.sdf',folder/'mass_report.json',root/'simulation/alice_23dof.urdf',root/'rl_training/alice_23dof.xml'}
for f in list(assets):
    if f==src:continue
    if f.suffix!='.json':ET.parse(f)
    assert sha(f)==(sync['sdf']['sha256'] if f.suffix=='.sdf' else sync['mass_report' if f.suffix=='.json' else f.suffix[1:]])
for n,d in sync['subassemblies'].items():
    f=root/'cad/subassemblies'/n
    assets.add(f)
    assert sha(f)==d['sha256'] and d['passed']
for n,d in ledger['images'].items():
    path=folder/n if 'atlas' in n else folder/'precision_audit'/n
    assert sha(path)==d['sha256']
    assets.add(path)
for n,d in ledger['meshes']['parts'].items():
    path=root/'simulation/alice_meshes'/(n+'.stl')
    assert sha(path)==d['sha256'] and d['passed']
    assets.add(path)
table=folder/ledger['provenance']['pair_csv']
assert sha(table)==ledger['distance_table']['sha256']
rows=list(csv.reader(table.open()))[1:]
pairs=set(itertools.combinations(sorted(ledger['graph']['nearest_external_mm']),2))
assert len(pairs)==len(rows)==ledger['distance_table']['exact']
for a,b,lb,d in rows:
    pairs.remove((a,b))
    assert math.isfinite(float(d)) and float(d)>=0 and float(d)>=float(lb)-.0001
assert not pairs
assets.update([table,folder/'gate1_status.json',folder/'gate1_zero_gap_freeze_audit.json',root/'test_alice_spec.py',folder/'README.md'])
for key in ['physics_smoke','spec_tests','fem_stress_report','pose_audit','slicer_receipts','file_audit','leg_geometry','leg_exports']:
    assets.add(folder/(key+'.json'))
for f in (folder/'precision_audit').glob('*'):
    if f.is_file():assets.add(f)
for k,d in read(folder/'slicer_receipts.json').items():
    assert sha(root/d['gcode'])==d['gcode_sha256']
    assert sha(folder/'standing_neutral_stl'/(k+'.stl'))==d['assembly_mesh_sha256']
for f in (root/'cad').glob('*.py'):assets.add(f)
manifest={str(p.relative_to(root).as_posix()):sha(p) for p in sorted(assets)}
(folder/'release_sha256.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')
print('Verified',len(manifest),'hashes,',len(ledger['checks']),'audit checks,',len(release['checks']),'regression checks,',len(rows),'distances')
print('FREEZE_READY_FOR_GATE2',release['FREEZE_READY_FOR_GATE2'],release['assembly_sha256'])
