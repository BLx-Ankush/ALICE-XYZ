"""Check provenance, report real gate outcomes and issue a review-only BOM."""
from pathlib import Path
import json,hashlib,zipfile,csv,os,stat
from design import parts
D=Path(__file__).resolve().parent
R=D.parent;E=D/'exports';B=D/'pelvis_power_board'
def load(f):return json.loads(f.read_text(encoding='utf-8-sig'))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
manifest=R/'cad/exports/gate1_final/release_sha256.json'
ledger=load(manifest)
assert len(ledger)==361 and all(sha(R/k)==v for k,v in ledger.items())
cad=R/'cad/ALICE_Gate2A_With_Board1.FCStd'
step=E/'board1_pelvis.step'
pcb=B/'alice_pelvis_power.kicad_pcb'
erc,drc,fit,power,cu=[load(E/(n+'.json')) for n in ('board1_erc','board1_drc','board1_fit','board1_power_transient_report','board1_copper')]
assert not cad.stat().st_mode & stat.S_IWRITE
assert fit['cad_sha256']==sha(cad) and fit['source_sha256']==sha(step) and fit['integrity']['sha256']==sha(manifest)
assert cu['pcb_sha256']==power['copper_source']==sha(pcb)
assert {n for n in fit['poses']}=={'standing_neutral','fold_to_carry_pod'}
cli=load(R/'.cache/board1/cli_exit.json')
assert cli==dict(erc=0,drc=0)
counts=dict(erc=sum(len(q['violations']) for q in erc['sheets']),drc=len(drc['violations']),unrouted=len(drc['unconnected_items']),parity=len(drc['schematic_parity']))
assert max(counts.values())==0
with zipfile.ZipFile(E/'board1_pelvis_gerbers.zip') as z:
    assert z.testzip()==None
    fab=[f.filename for f in z.infolist() if f.file_size]
    assert len([a for a in fab if a.endswith('.drl')])==2 and len(fab)>=10
with zipfile.ZipFile(cad) as z:
    assert z.testzip()==None and 'Document.xml' in z.namelist()
with (E/'board1_bom_review.csv').open('w',newline='',encoding='utf-8-sig') as file:
    w=csv.writer(file)
    w.writerow(['Ref','Value','Group','Symbol','Footprint','X_mm','Y_mm','deg','Pads 1..N'])
    for r,p in parts.items():
        if p['fp']:w.writerow([r,p['value'],p['group'],p['lid'],p['fp'],*p['at'],' | '.join(x or 'NC' for x in p['nets'].values())])
cases=power['cases']
assert all(c['cross_check'] for c in cases.values())
models=load(E/'board1_step_models.json')
hardware=load(R/'.cache/board1/pads.json')
def pad(ref,num):return next(a for a in hardware if a['r']==ref and a['pin']==str(num))
assert abs(pad('J16',1)['y']-pad('J15',1)['y']-22.86)<1e-5
exits=load(E/'board1_frozen_interfaces.json')['leads']
map_hip={}
for side,j,k in [('L','J5','J8'),('R','J6','J9')]:
    x,y,z=exits[side]['xyz']
    map_hip[side]=dict(endpoint_mm=[x,y,z],STS_center_y_error_mm=abs(30-pad(j,2)['y']-y),hub_center_y_error_mm=abs(30-pad(k,4)['y']-y))
def entry(n):return cases[n]['ngspice']
proj=dict(project='ALICE / Board 1 / Rev A',gate='2A',status='HOLD',release_ready=False,fabrication_authorized=False,energization_authorized=False,
    frozen_gate1=dict(verified=len(ledger),changed=0,manifest_sha256=sha(manifest)),
    kicad=dict(version=drc['kicad_version'],**counts,erc_exit=cli["erc"],drc_exit=cli["drc"],footprints=sum(bool(d['fp']) for d in parts.values()),gerbers_and_drills=fab,step_proxies=[k for k,v in models.items() if v!='stock']),
    placement=dict(rectangle_mm=[85,60],overall_mm=[91.4,66.4],mounting_grid_mm=[85,60],hole_mm=3.2,thickness_nominal_mm=1.6,devkit=fit['devkit'],hip=map_hip),
    fit=dict(passed=fit['fit_pass'],cad_readonly=True,max_axis_error_mm=max(fit['mounting_errors_mm']),tail_min_mm=fit['tail_min_mm'],physical={mode:{k:v['mm3'] for k,v in d['physical'].items()} for mode,d in fit['poses'].items()},USB_service_shell_mm3={mode:d['USB_access']['pelvis']['mm3'] for mode,d in fit['poses'].items()},module_conflicts=fit['internal_module'],USB_path_clear=fit['USB_path_clear']),
    power=dict(modeled_corners_passed=power['modeled_pass'],crosschecked=True,split_surge=entry('stand_split'),servo_only_surge=entry('stand_all_servo'),braking_accept=entry('brake_accept'),braking_block=entry('brake_block'),unprotected_diagnostic=entry('passive_only_diagnostic'),physical_measurements=False,servo_12p6V_limit_passed=all(q['ngspice']['servo_peak_V']<=12.6 for k,q in cases.items() if not k.startswith('passive'))),
    holds=['Installed assembly interferes with frozen lid in both poses.','Rear USB service corridors obstructed. Native DevKitC-1 v1.1 uses Micro-B.','Unregulated leg rail can exceed 12.6 V. Confirm exact servo rating and provide suitable voltage conditioning.','Qualify external dump, component ratings, branch protection, charging, startup straps, and actual harness / adapters before any build.'],
    assumptions=['3.2 mm stock M3 NPTH versus 3.3 mm frozen placeholder bores. Centers and outer geometry preserved.','Plug and module envelopes are provisional. No mating tails beyond frozen hip routes or external dump body included.','Cable-facing edge placement uses vertical plugs. Exit alignment does not demonstrate completed harness routing.','No production BOM or bench qualification. See PINOUT_BOARD1.md.'])
paths=[cad,pcb,B/'alice_pelvis_power.kicad_sch',B/'alice_pelvis_power.kicad_pro',B/'PINOUT_BOARD1.md',*sorted(E.glob('board1_*')),*sorted(E.glob('*.csv')),*sorted((D/'spice').glob('*.cir'))]
proj['sha256']={f.relative_to(R).as_posix():sha(f) for f in paths}
(E/'gate2a_status.json').write_text(json.dumps(proj,indent=2))
print('Frozen',len(ledger),counts,'fit',fit['fit_pass'],'model',power['modeled_pass'],'release',proj['status'])
print('Internal module',sum(v['mm3'] for v in fit['internal_module'].values()),'USB',sum(v['mm3'] for v in fit['USB_internal'].values()))
