"""Reconcile the submitted board files and their evidence. Fail closed for hardware use."""
import json,hashlib,zipfile,sys,math
from pathlib import Path
from PIL import Image
root=Path(__file__).resolve().parents[2]
p=root/'pcb'
e=p/'exports'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):return json.loads(path.read_text(encoding='utf-8-sig'))
def load(name):return read(e/(name+'.json'))
def check_manifest(path,base,count):
    m=read(path)
    assert len(m)==count and all(sha(base/k)==v for k,v in m.items()),path
    return count
fit=load('gate2_complete_fit')
integ=fit['integrity']
ledger=root/'cad/exports/gate1_final/release_sha256.json'
assert check_manifest(ledger,root,361)==integ['gate1']['verified'] and sha(ledger)==integ['gate1']['sha256']=='4030edaf6f4826644bea49188742ce2a289552bb74ffefbaff9d5d8f4dd1d3a5'
a=load('gate2a_status')
assert sha(e/'gate2a_status.json')==integ['board1_status_sha256']=='e684c2980762caa4d22479a4542c1f05efea6f86103fd1138863a5f5d72b2a9c'
assert len(a['sha256'])==65 and all(sha(root/k)==h for k,h in a['sha256'].items())
archive=p/'pelvis_power_board/archive_revA'
assert check_manifest(archive/'manifest.json',archive,53)==integ['archive_verified']
assert load('gate2_interfaces')['integrity']==integ
assembly=root/'cad/ALICE_Gate2_Complete_3Boards.FCStd'
assert sha(assembly)==fit['assembly_sha256']
models={};checks={};sources=[];proxies=set()
for i,tag,project,name in [(2,'board2','torso_expression_board/alice_torso_manip','board2_torso'),(3,'board3','head_satellite_board/alice_head_hub','board3_head'),(4,'board3_crown','head_satellite_board/crown/alice_crown_touch','board3_crown')]:
    b=p/project
    pcb=b.with_suffix('.kicad_pcb')
    em=load(tag+'_models')
    assert sha(pcb)==em['pcb_sha256']
    models[i]=em['placement']
    proxies.update(k for k,v in em['models'].items() if v=='envelope')
    sources.append(pcb)
    erc,drc=load(tag+'_erc'),load(tag+'_drc')
    exitdata=read(root/f'.cache/board{i}/cli_exit.json')
    assert erc['source']==b.with_suffix('.kicad_sch').name and drc['source']==pcb.name
    counts=dict(erc=sum(len(s['violations']) for s in erc['sheets']),drc=len(drc['violations']),unrouted=len(drc['unconnected_items']),parity=len(drc['schematic_parity']))
    assert exitdata==dict(erc=0,drc=0,severity='all',schematic_parity=True) and not any(counts.values()),counts
    step=e/(name+'.step')
    assert sha(step)==fit['details'][str(i)]['step_sha256']
    with zipfile.ZipFile(e/(name+'_gerbers.zip')) as z:
        assert z.testzip() is None
        files=z.namelist()
        for suffix in ['.gtl','.gbl','.gm1','.gto','.gbo','.gts','.gbs','.gtp','.gbp','-PTH.drl','-NPTH.drl']:
            assert any(f.endswith(suffix) and z.getinfo(f).file_size>0 for f in files),suffix
    assert (e/(tag+'_schematic.pdf')).read_bytes().startswith(b'%PDF')
    with Image.open(e/(tag+'_schematic.png')) as im:im.verify()
    if i!=4:
        with Image.open(e/(name+'_3d_installed.png')) as im:im.verify()
    checks[tag]=dict(kicad=drc['kicad_version'],exit=exitdata,counts=counts,fabrication_files=len(files),STEP_solids=fit['details'][str(i)]['step_solids'],mated=len(fit['details'][str(i)]['mated']),ignored_rules_by_project={x:[y['key'] for y in report['ignored_checks']] for x,report in [('erc',erc),('drc',drc)]})
def nets(b,r):return list(models[b][r]['nets'].values())
assert nets(2,'J1')==['+12V_TRUNK','GND','CAN_H','CAN_L']
assert nets(2,'J15')==[None,'USB_DM','USB_DP','GND','U0TXD','U0RXD']
assert nets(2,'J6')==['+6V0_MICRO_SERVO','GND','SPI_SCK','SPI_MOSI','+3V3_TORSO','SDA','SCL','STS_DATA']
assert [dict({'+6V0_MICRO_SERVO':'+6V0_ANT','+3V3_TORSO':'+3V3_HEAD'}).get(n,n) for n in nets(2,'J6')]==nets(3,'J1')
assert nets(3,'J5')==nets(4,'J1')
assert models[2]['R14']['value']=='120R R_TERM2'
for n in (2,3,4,5):assert nets(2,'J'+str(n))==['+11V6_SERVO_UPPER','GND','STS_DATA']
for n in (16,17):assert nets(2,'J'+str(n))==['+6V0_MICRO_SERVO','GND','STS_DATA']
sys.path.insert(0,str(p/'spice'))
from b2_copper import Board,elements,val,data
board=Board(sources[0])
gpio={1:'LED_IN',2:'SPK_SD_EN',4:'CAN_TX',5:'CAN_RX',7:'LIDAR_PWM',8:'SDA',9:'SCL',11:'MIC_WS',12:'MIC_SCK',13:'MIC_SD_FR',14:'MIC_SD_LR',15:'LIDAR_RX',16:'STS_TXEN',17:'STS_TX',18:'STS_RX',19:'USB_DM_SOC',20:'USB_DP_SOC',35:'SPI_MOSI',36:'SPI_SCK',40:'SPK_BCLK',41:'SPK_LRCK',42:'SPK_DIN',43:'U0TXD',44:'U0RXD',46:'IBAT_ALERT_N'}
mcu=models[2]['U8']
names={v[0]:k for k,v in mcu['pininfo'].items()}
for n,signal in gpio.items():
    symbol={19:'USB_D-',20:'USB_D+',43:'TXD0',44:'RXD0'}.get(n,'IO'+str(n))
    pad=names[symbol]
    assert mcu['nets'][pad]==signal and 'U8.'+pad in [z[0] for z in board.pads[signal]],(n,signal)
assert all('J15.'+str(pad) in [z[0] for z in board.pads[net]] for pad,net in enumerate(nets(2,'J15'),1) if net)
def trace(prefix):
    lengths=[math.dist(data(x,'start'),data(x,'end')) for x in elements(board.doc,'segment') if val(x,'net','').startswith('/'+prefix)]
    assert lengths
    return dict(segment_mm=sum(lengths),vias=sum(val(x,'net','').startswith('/'+prefix) for x in elements(board.doc,'via')))
routing={s:trace(s) for s in ['USB_DP','USB_DM','CAN_H','CAN_L','TG','BG','FB11']}
power=load('board2_power_transient_report')
assert power['board2_sha256']==sha(sources[0])==load('board2_power_copper')['pcb_sha256']
assert power['board1_sha256']==sha(p/'pelvis_power_board/alice_pelvis_power.kicad_pcb')
cases=power['cases']
assert {'surge_ocv','surge_ocv_98pct','brake_block'}==set(power['required'])
voltage_ok=power['modeled_pass'] and power['all_crosschecked'] and all(cases[k]['meets_limits'] and cases[k]['cross_check'] for k in power['required'])
summary={k:{**{n:round(d['ngspice'][n],6) for n in ['servo_min_V','servo_local_peak_V','micro_local_peak_V','logic_min_V','mcu_min_V','trunk_peak_A']},'required':k in power['required'],'within_operating_limits':d['meets_limits'],'crosschecked':d['cross_check']} for k,d in cases.items()}
mass=load('board3_mass_report')
for tag,i in [('hub',3),('crown',4)]:assert mass[tag]['step_sha256']==fit['details'][str(i)]['step_sha256']
packing=load('board3_neck_packing')
assert set(fit['poses'])=={'standing_neutral','fold_to_carry_pod','excited_high_lift'}
overlap={mode:{k:d[k]['overlap_mm3'] for k in ['board2','board3','service_open_rear']} for mode,d in fit['poses'].items()}
axes={i:max(fit['details'][i]['mount_errors_mm']) for i in ('2','3')}
passed=all([fit['fit_pass'],voltage_ok,mass['hub']['total_g']<=10,max(axes.values())<.05,all(packing[i]['overlap_mm3']==0 for i in ['neck','waist'])])

files=[p/'GATE2B.md',assembly,*[p/q for q in ['gate2_interfaces.py','gate2_auxiliary.py','verify_all_3boards_3d_fit.py','render_gate2.py','build_gate2b.ps1']]]
for folder in ['gate2b','torso_expression_board','head_satellite_board']:
    files.extend(x for x in (p/folder).rglob('*') if x.is_file() and x.suffix not in ['.kicad_prl','.pyc','.lck'] and not x.name.startswith('~'))
for glob in ['board2_*','board3_*','gate2_interfaces.json','gate2_complete_fit.json']:files.extend(e.glob(glob))
files.extend((p/'spice').glob('b2_*'))
files.append(p/'spice/sim_board2_power.py')
status=dict(status='VIRTUAL_CHECKS_PASSED_HARDWARE_HOLD' if passed else 'HOLD',hardware_release=False,
    scope='KiCad project rules, modeled rail limits, static B-Rep checks in three poses and straight cable sections. No bench data.',
    integrity=integ,boards=checks,checked_GPIO_nets=gpio,trace_screen=routing,fit_pass=fit['fit_pass'],mount_axis_error_mm=axes,overlap_mm3=overlap,proxies=sorted(proxies),assembly_limits=fit['assembly_limits'],
    service=fit['service'],estimated_hub_g=mass['hub']['total_g'],estimated_with_crown_carrier_nylon_g=mass['installed_estimate_g'],
    section_gap_mm={k:packing[k]['minimum_gap_mm'] for k in ['neck','waist']},cabling_limits=packing['limits'],
    voltage_gate=voltage_ok,power=summary,power_limits=power['limitations'],
    hardware_holds=['Board 1 J4 and Board 2 J1 have one power contact each way. The proposed 10 A event exceeds connector continuous ratings. Qualify the complete path or revise it before any load test.',
    'Only millivolts of modeled margin under 98% duty. The higher resistance, all-AWG18 at 98%, and simultaneous 3 A micro cases miss 9 V. Include tolerances, pack aging, lower body, inrush and thermal rise.',
    'Check inductor saturation, FET losses, short-circuit protection, compensation, switching integrity, shunt Kelvin error, EMI and LDO dissipation. Verify alternate package envelopes, real plug travel and full loom paths.',
    'Qualify the single neck return for combined loads. Validate the GPIO46 strap and alert pull-up, USB and CAN integrity, audio synchronization, touch noise and camera flex. No camera host or live firmware test included.'],
    sha256={x.relative_to(root).as_posix():sha(x) for x in sorted(files)})
(e/'gate2_complete_status.json').write_text(json.dumps(status,indent=2,allow_nan=False))
print(status['status'],len(files),routing)
if not passed:raise SystemExit(1)

