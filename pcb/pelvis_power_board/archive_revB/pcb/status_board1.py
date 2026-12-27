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
    assert {Path(n).suffix for n in fab}==set('.gtl .gbl .gtp .gbp .gts .gbs .gto .gbo .gm1 .drl .gbrjob'.split())
    stack=json.loads(z.read(next(n for n in fab if n.endswith('.gbrjob'))))['MaterialStackup']
    assert [l['Thickness'] for l in stack if l['Type']=='Copper']==[.07,.07]
    assert abs(sum(l.get('Thickness',0) for l in stack)-1.6)<1e-6
    assert len([a for a in fab if a.endswith('.drl')])==2 and len(fab)>=10
with zipfile.ZipFile(cad) as z:
    assert z.testzip()==None and 'Document.xml' in z.namelist()
with (E/'board1_bom_review.csv').open('w',newline='',encoding='utf-8-sig') as file:
    w=csv.writer(file)
    w.writerow(['Ref','Value','Group','Symbol','Footprint','Layer','Populate','X_mm','Y_mm','deg','Pads 1..N'])
    for r,p in parts.items():
        if p['fp']:w.writerow([r,p['value'],p['group'],p['lid'],p['fp'],'B' if p.get('back') else 'F','DNP' if r=='R5' else 'review',*p['at'],' | '.join(x or 'NC' for x in p['nets'].values())])
cases=power['cases']
assert all(c['cross_check'] for c in cases.values())
models=load(E/'board1_step_models.json')
archive=B/'archive_revA'
old=load(archive/'manifest.json')
assert len(old)==53 and all(sha(archive/n)==h for n,h in old.items())
assert all(abs(v-w)<.0001 for v,w in zip(fit['board_outline_mm'],[91.4,66.4]))
assert len(fit['mounting_errors_mm'])==4
assert {'mate_leg_hub_L','mate_leg_hub_R','mate_HUB_IO_L','mate_HUB_IO_R','mate_TRUNK','mate_KICK','mate_CHG','mate_TOF_0','mate_TOF_1','mate_TOF_2','mate_TOF_3','IMU_SPI_module','lead_0','lead_1','lead_2','lead_3','chassis_LTO150'}<=fit['internal_module'].keys()
obs={'pelvis','battery_4s1p_lifepo4','pelvis_charge_port','pelvis_battery_door','drive_kickstand_pitch','pelvis_pcb1_standoffs','kickstand_pitch_kickstand','loom_hip_L','loom_hip_R'}
for scene in fit['poses'].values():
    assert all(obs<=scene[k].keys() for k in ['physical','USB_access'])
def free(entries):
    return bool(entries) and all(q['mm3']==0 and not q['by_item_mm3'] for q in entries.values())
geometry=(fit['fit_pass'] and fit['zero_overlap'] and fit['USB_path_clear'] and fit['service_sweep_length_mm']>=30 and fit['assembly_only_USB']
    and all(free(scene[k]) for scene in fit['poses'].values() for k in ('physical','USB_access'))
    and free(fit['USB_internal']) and free(fit['internal_module']) and fit['max_above_top_mm']<=9.5 and fit['lid_margin_mm']>=1.5
    and fit['connector_height_mm']<=7.5 and fit['chassis_dump']['stack_height_mm']<=6.5 and fit['chassis_dump']['service_gap_mm']>0)
need={'stand_split','stand_all_servo','stand_split_98pct','stand_all_servo_98pct','brake_accept','brake_block'}
assert need|{'passive_only_diagnostic'}==cases.keys()
for k in need:
    i=cases[k]['input']
    assert i['active']
    if k.startswith('brake'):
        assert i['V_oc']==14.6 and i['wheel_A']==-6.5 and i['reverse_blocked']==(k=='brake_block') and i['duration_s']>=.04
    else:
        assert i['V_oc']==10.2 and i['leg_A']+i['wheel_A']==14 and i['duration_s']>=.1
        assert cases[k]['max_duty']==(.98 if k.endswith('98pct') else .99)
def entry(n):return cases[n]['ngspice']
rails=[cases[k][m] for k in need for m in ('ngspice','python_implicit')]
electrical=power['modeled_pass'] and all(cases[k]['meets_limits'] and cases[k]['cross_check'] for k in need) and all(
    max(q['bus_peak_V'],q['wheel_peak_V'])<=16.0 and max(q['servo_peak_V'],q['regulator_peak_V'])<=12.4 and q['servo_min_V']>=9.0 and q['logic_min_V']>=4.75 and q['mcu_min_V']>=3.25 for q in rails)
assert (E/'board1_pelvis_3d_installed.png').stat().st_mtime>= (E/'board1_fit.json').stat().st_mtime
assert (E/'board1_pelvis_gerbers.zip').stat().st_mtime>=pcb.stat().st_mtime and step.stat().st_mtime>=pcb.stat().st_mtime
assert all(t in pcb.read_text(encoding='utf8') for t in ['(copperpour not_allowed)','(tracks not_allowed)','(vias not_allowed)','(pads not_allowed)','ESP32-S3-WROOM-1-N8','+11V6_SERVO_LEG'])
virtual=geometry and electrical and not any(counts.values())
proj=dict(project='ALICE / Board 1 / Rev B',gate='2A',status='VIRTUAL_VERIFIED_READY_FOR_GATE2B' if virtual else 'HOLD',release_ready=virtual,
    scope='Virtual Board 2 integration only',fabrication_authorized=False,energization_authorized=False,
    frozen_gate1=dict(verified=len(ledger),changed=0,manifest_sha256=sha(manifest)),archive_revA=dict(verified=len(old),manifest_sha256=sha(archive/'manifest.json')),
    kicad=dict(version=drc['kicad_version'],**counts,erc_exit=cli["erc"],drc_exit=cli["drc"],footprints=sum(bool(d['fp']) for d in parts.values()),gerbers_and_drills=fab,step_proxies=[k for k,v in models.items() if v!='stock']),
    placement=dict(rectangle_mm=[85,60],overall_mm=[91.4,66.4],mounting_grid_mm=[85,60],hole_mm=3.2,thickness_nominal_mm=1.6,copper_um=[70,70],module=fit['module']),
    fit=dict(passed=geometry,cad_readonly=True,max_axis_error_mm=max(fit['mounting_errors_mm']),tail_min_mm=fit['tail_min_mm'],max_above_top_mm=fit['max_above_top_mm'],lid_margin_mm=fit['lid_margin_mm'],chassis_dump=fit['chassis_dump'],
        physical={mode:{k:v['mm3'] for k,v in d['physical'].items()} for mode,d in fit['poses'].items()},USB_service_shell_mm3={mode:d['USB_access']['pelvis']['mm3'] for mode,d in fit['poses'].items()},module_conflicts={n:d for n,d in fit['internal_module'].items() if d['mm3']},USB_path_clear=fit['USB_path_clear'],USB_service_travel_mm=fit['service_sweep_length_mm'],external_USB_access=False,service_note=fit['service_note']),
    power=dict(modeled_corners_passed=electrical,crosschecked=all(c['cross_check'] for c in cases.values()),max_voltage_extrema_delta_V=max(v for c in cases.values() for n,v in c['absolute_deltas'].items() if n.endswith('_V')),
        split_surge=entry('stand_split'),servo_only_surge=entry('stand_all_servo'),split_98pct=entry('stand_split_98pct'),servo_only_98pct=entry('stand_all_servo_98pct'),braking_accept=entry('brake_accept'),braking_block=entry('brake_block'),unprotected_diagnostic=entry('passive_only_diagnostic'),physical_measurements=False,servo_12p6V_limit_passed=all(q['servo_peak_V']<=12.6 for q in rails)),
    holds=[v for v,ok in [('Mechanical',geometry),('Rail limits',electrical)] if not ok],
    hardware_pending=['Dump load, clip, thermal path, repetition rate and lost-bias response. TVS alone exceeds the limit.','Converter compensation, real current limit, temperature, BMS, charging, branch protection and loaded voltage at the actuators.','Fabricator capability for 70 um Cu, 0.16 mm tracks and gaps. Validate mating parts, termination routes, straps, USB signal integrity and RF.'],
    assumptions=fit['notes']+power['limitations'])
paths=[cad,archive/'manifest.json',*sorted(B.glob('*.kicad_*')),*sorted(B.glob('*-lib-table')),B/'PINOUT_BOARD1.md',*sorted(E.glob('board1_*')),*sorted(E.glob('*.csv')),*sorted(E.glob('*_ngspice.log')),*sorted((D/'spice').glob('*.cir')),*sorted((D/'spice').glob('*.py')),*sorted(D.glob('*.py')),*sorted(D.glob('*.ps1')),D/'maze.c']
proj['sha256']={f.relative_to(R).as_posix():sha(f) for f in paths if f.suffix!='.kicad_prl'}
(E/'gate2a_status.json').write_text(json.dumps(proj,indent=2))
print('Frozen',len(ledger),'Rev A',len(old),counts,'fit',geometry,'model',electrical,'release',proj['status'])
