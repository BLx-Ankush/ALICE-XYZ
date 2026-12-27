"""Recheck current boards, protected releases and cross-tool evidence. Fail before publishing on any error."""
import sys,math,zipfile
from snapshot import *
from PIL import Image
if not __debug__: raise RuntimeError('Run without -O')
root,p,e=ROOT,D,E
def load(name):return read(e/(name+'.json'))
check_only='--verify' in sys.argv
lock=e/'gate2_sha256.json'
final=e/'gate2_complete_status.json'
if check_only:
    assert sha(lock)==read(final)['manifest_sha256']
    validate(root,read(lock))
fit=load('gate2_complete_fit')
integ=verify()
assert integ==fit['integrity']==load('gate2_interfaces')['integrity']
local=load('board1_fit')
assert local==fit['details']['1'] and local['fit_pass'] and local['USB_path_clear']
assert local['max_above_top_mm']<=8.5 and local['lid_margin_mm']>=1.5
assert sha(root/'cad/ALICE_Gate2A_With_Board1.FCStd')==local['cad_sha256']
assembly=root/'cad/ALICE_Gate2_Complete_3Boards.FCStd'
assert sha(assembly)==fit['assembly_sha256']
models={};checks={};sources=[];proxies=set()
for i,tag,project,name in [(1,'board1','pelvis_power_board/alice_pelvis_power','board1_pelvis'),(2,'board2','torso_expression_board/alice_torso_manip','board2_torso'),(3,'board3','head_satellite_board/alice_head_hub','board3_head'),(4,'board3_crown','head_satellite_board/crown/alice_crown_touch','board3_crown')]:
    b=p/project
    pcb=b.with_suffix('.kicad_pcb')
    if i>1:
        em=load(tag+'_models')
        assert sha(pcb)==em['pcb_sha256']
        models[i]=em['placement']
        proxies.update(k for k,v in em['models'].items() if v=='envelope')
    sources.append(pcb)
    erc,drc=load(tag+'_erc'),load(tag+'_drc')
    if i<=2:
        for k,ref in [('erc',erc),('drc',drc)]:
            fresh=read(root/f'.cache/board{i}/final_{k}.json')
            assert {x:y for x,y in fresh.items() if x!='date'}=={x:y for x,y in ref.items() if x!='date'}
    exitdata='fresh CLI, severity all and parity' if i<=2 else 'protected prior KiCad results'
    assert erc['source']==b.with_suffix('.kicad_sch').name and drc['source']==pcb.name
    counts=dict(erc=sum(len(s['violations']) for s in erc['sheets']),drc=len(drc['violations']),unrouted=len(drc['unconnected_items']),parity=len(drc['schematic_parity']))
    assert not any(counts.values()),counts
    step=e/(name+'.step')
    assert sha(step)==(local['source_sha256'] if i==1 else fit['details'][str(i)]['step_sha256'])
    with zipfile.ZipFile(e/(name+'_gerbers.zip')) as z:
        assert z.testzip() is None
        files=z.namelist()
        for suffix in ['.gtl','.gbl','.gm1','.gto','.gbo','.gts','.gbs','.gtp','.gbp','-PTH.drl','-NPTH.drl']:
            assert any(f.endswith(suffix) and z.getinfo(f).file_size>0 for f in files),suffix
    assert (e/(tag+'_schematic.pdf')).read_bytes().startswith(b'%PDF')
    if i>1:
        with Image.open(e/(tag+'_schematic.png')) as im:im.verify()
    if i!=4:
        with Image.open(e/(name+'_3d_installed.png')) as im:im.verify()
    checks[tag]=dict(kicad=drc['kicad_version'],exit=exitdata,counts=counts,fabrication_files=len(files),STEP_solids=local['step_solid_count'] if i==1 else fit['details'][str(i)]['step_solids'],mated=None if i==1 else len(fit['details'][str(i)]['mated']),ignored_rules_by_project={x:[y['key'] for y in report['ignored_checks']] for x,report in [('erc',erc),('drc',drc)]})
def nets(b,r):return list(models[b][r]['nets'].values())
assert nets(2,'J1')==['+12V_TRUNK'] and nets(2,'J18')==['GND'] and nets(2,'J14')==['CAN_H','CAN_L']
assert nets(2,'J15')==[None,'USB_DM','USB_DP','GND','U0TXD','U0RXD']
assert nets(2,'J6')==['+6V0_MICRO_SERVO','GND','SPI_SCK','SPI_MOSI','+3V3_TORSO','SDA','SCL','STS_DATA']
assert [dict({'+6V0_MICRO_SERVO':'+6V0_ANT','+3V3_TORSO':'+3V3_HEAD'}).get(n,n) for n in nets(2,'J6')]==nets(3,'J1')
assert nets(3,'J5')==nets(4,'J1')
assert models[2]['R14']['value']=='120R R_TERM2'
for n in (2,3,4,5):assert nets(2,'J'+str(n))==['+11V6_SERVO_UPPER','GND','STS_DATA']
for n in (16,17):assert nets(2,'J'+str(n))==['+6V0_MICRO_SERVO','GND','STS_DATA']
sys.path.insert(0,str(p/'spice'))
from b2_copper import Board,elements,val,data
board=Board(sources[1])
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
routing={s:trace(s) for s in ['USB_DP','USB_DM','CAN_H','CAN_L','TG','BG','FB_H','FB_L']}
power=load('board2_power_transient_report')
assert power['board2_sha256']==sha(sources[1])==load('board2_power_copper')['pcb_sha256']
assert power['board1_sha256']==sha(p/'pelvis_power_board/alice_pelvis_power.kicad_pcb')
cases=power['cases']
def pinmap(b,ref):
    return {x[0].split('.')[1]:k for k,v in b.pads.items() for x in v if x[0].startswith(ref+'.')}
pelvis=Board(sources[0])
for b,src,archive,plus,minus,can in [(pelvis,sources[0],A,'J4','J16','J17'),(board,sources[1],B,'J1','J18','J14')]:
    prior=Board(archive/src.relative_to(root))
    assert pinmap(b,'U8')==pinmap(prior,'U8')
    for r,n in [(plus,'+12V_TRUNK'),(minus,'GND')]:
        assert b.parts[r].startswith('7466303') and pinmap(b,r)=={'1':n}
    assert pinmap(b,can)=={'1':'CAN_H','2':'CAN_L'}
assert board.parts['U10']=='LT8210FE' and board.parts['L2']=='XAL1060-222MEC'
assert all(board.parts[k]=='SiRA12DP' for k in ['Q3','Q4','Q6','Q7'])
for k in ('2','3'):assert pinmap(board,'U10')[k]=='VDD_BB'
for i in (8,9):assert pinmap(board,'D'+str(i))=={'1':'BST'+str(i-7),'2':'DRV10'}
assert board.parts['R45'].startswith('2m') and board.parts['R26'].startswith('1m5')
print('Confirmed board mapping and protected files',integ,routing)
leg=load('board1_power_transient_report')
assert leg['modeled_pass'] and leg['copper_source']==load('board1_copper')['pcb_sha256']==power['board1_sha256']==load('board2_power_upstream')['pcb_sha256']
assert set(cases)==set(power['required']) and len(cases)>=26 and power['modeled_pass'] and power['all_crosschecked']
assert {'combined_terminal','combined_terminal_hot_lowref','combined_terminal_hot_preload_lowref','combined_terminal_hot_highref','combined_max','brake_max_highref','brake_block','brownout','soft_start'}<=set(cases)
rated=power['harness']['connector_rating_20C_A']
assert rated==50 and power['harness']['awg']==16 and power['harness']['contact_pairs']==4
def results(names):
    return [cases[n][m] for n in names for m in ['ngspice','python_implicit']]
def limits(names):
    data=results(names)
    peak=max(max(abs(x['trunk_min_A']),abs(x['trunk_peak_A'])) for x in data)
    return dict(servo_min_V=min(x['servo_min_V'] for x in data),servo_peak_V=max(max(x['servo_local_peak_V'],x['servo_peak_V']) for x in data),
        logic_min_V=min(x['logic_min_V'] for x in data),mcu_min_V=min(x['mcu_min_V'] for x in data),peak_A=peak,rating_fraction=peak/rated)
cert=[n for n in cases if n.startswith('combined_terminal') and 'contact5' not in n]
for n in cert:
    v=cases[n]['input']
    assert v['location']=='loaded battery terminals' and set(v['source_V'])=={10.2}
    assert max(v['servo_A'])==10.74 and max(v['micro_steps'])==3 and v['joint_ohm']==.003
    assert v['trunk_ohms']>=.02011 and v['wire_design']=='AWG16'
    if 'hot' in n:assert v['cu_multiplier']>1.21
overall=limits(set(cases)-{'soft_start'})
loaded=limits(cert)
brake=limits([k for k in cases if k.startswith('brake')])
assert overall['servo_min_V']>=9.2 and overall['servo_peak_V']<=12.4 and overall['logic_min_V']>=4.75 and overall['mcu_min_V']>=3.25
assert brake['servo_peak_V']<=11.65 and overall['rating_fraction']<=.72 and loaded['rating_fraction']<=1/1.4
summary={}
for k,d in cases.items():
    assert d['cross_check'] and d['meets_limits']
    summary[k]=limits([k])
    assert summary[k]['rating_fraction']<=.72
    assert (p/'spice'/('b2_'+k+'.cir')).is_file()
    for suffix in (['.csv','.log']+([] if k=='soft_start' else ['_precharge.csv'])):
        assert (e/('board2_power_'+k+suffix)).stat().st_size>0
    if 'pack_terminal_min_V' in d:summary[k]['pack_terminal_min_V']=d['pack_terminal_min_V']
print('Loaded',loaded,'braking',brake,'all energized',overall)
mass=load('board3_mass_report')
for tag,i in [('hub',3),('crown',4)]:assert mass[tag]['step_sha256']==fit['details'][str(i)]['step_sha256']
packing=load('board3_neck_packing')
assert mass['hub']['total_g']<=10 and all(packing[i]['overlap_mm3']==0 for i in ['neck','waist'])
assert set(fit['poses'])=={'standing_neutral','fold_to_carry_pod','excited_high_lift'}
overlap={mode:{k:d[k]['overlap_mm3'] for k in ['board1','board2','board3','service_open_rear']} for mode,d in fit['poses'].items()}
axes={i:max(fit['details'][i]['mount_errors_mm']) for i in ('2','3')}
axes['1']=max(local['mounting_errors_mm'])
spine=fit['details']['spine']
assert fit['fit_pass'] and max(axes.values())<.0001 and all(max(d.values())==0 for d in overlap.values())
assert spine['OD_mm']==5.3 and min(spine['minimum_interbundle_gap_mm'],spine['minimum_bore_gap_mm'])>0
print('Axis',axes)

def publish(path,value):
    if check_only:
        assert read(path)==json.loads(json.dumps(value)),path
    else:
        tmp=root/'.cache/board2'/('pending_'+path.name)
        tmp.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf8')
        tmp.replace(path)
def hashes(files):
    return {x.relative_to(root).as_posix():sha(x) for x in sorted(set(files)) if x.is_file() and x.suffix not in ['.kicad_prl','.pyc','.lck'] and not x.name.startswith('~')}
b1cad=root/'cad/ALICE_Gate2A_With_Board1.FCStd'
b1files=[b1cad,*sources[0].parent.glob('*'),*e.glob('board1_*')]
for name in leg['cases']:
    b1files.extend([e/(name+'.csv'),e/(name+'_ngspice.log'),p/'spice'/(name+'.cir')])
publish(e/'gate2a_status.json',dict(status='VIRTUAL_VERIFIED_REV_C',revision='C',release_ready=False,hardware_release=False,integrity=integ,
    kicad=checks['board1'],fit_pass=True,axis_error_mm=axes['1'],height_mm=local['max_above_top_mm'],lid_margin_mm=local['lid_margin_mm'],
    service=local['service_note'],modeled_pass=leg['modeled_pass'],trunk='J4 positive, J16 return, J17 CAN H/L. See gate2_complete_status.json for the paired release and bench holds.',sha256=hashes(b1files)))
files=[assembly,b1cad,*p.glob('*.py'),*p.glob('*.ps1'),p/'GATE2B.md',p/'maze.c']
for folder in ('gate2b','gate2final','pelvis_power_board','torso_expression_board','head_satellite_board','head_satellite_board/crown','spice'):
    files.extend((p/folder).glob('*'))
files.extend(x for x in e.glob('*') if x not in [final,lock])
files=[x for x in files if not (x.name.startswith(('board2_power_','b2_')) and '_98pct' in x.name)]
m=hashes(files)
assert all(str(x.relative_to(root).as_posix()) in m for x in sources)
publish(lock,m)
status=dict(status='VIRTUAL_VERIFIED_READY_FOR_GATE3',hardware_release=False,fabrication_authorized=False,energization_authorized=False,
    scope='Virtual design only. KiCad project rules, 20 C terminal rating, averaged converters and three static installed poses. No assembly-level current or thermal qualification.',
    integrity=integ,boards=checks,revision=['Board 1 Rev C','Board 2 Rev B','Board 3 unchanged','Crown unchanged'],U8_pad_maps_preserved=True,checked_GPIO_nets=gpio,trace_screen=routing,
    fit_pass=True,mount_axis_error_mm=axes,overlap_mm3=overlap,proxies=sorted(proxies),assembly_limits=fit['assembly_limits'],spine=spine,
    service=fit['service'],estimated_hub_g=mass['hub']['total_g'],estimated_with_crown_carrier_nylon_g=mass['installed_estimate_g'],
    section_gap_mm={k:packing[k]['minimum_gap_mm'] for k in ['neck','waist']},cabling_limits=packing['limits'],
    voltage_gate=True,power=summary,power_limits=power['limitations'],crosschecked_cases=len(cases),
    trunk=dict(terminal='Wuerth 7466303',rating_at_20C_A=rated,load_margin_factor=rated/loaded['peak_A'],qualification_mOhm_per_joint=3,measured=False),
    loaded_terminal_cases=cert,loaded_terminal_envelope=loaded,braking=brake,energized_diagnostics_included=overall,
    battery_boundary=power['certification_input'],gate3_requirements=dict(hungry_lift_inhibit_below_soc_pct=12,zero_watt_auto_park_soc_pct=5,cutoff_V=10,implemented_here=False),
    hardware_holds=power['hardware_pending']+['Confirm R13 and all current paths, branch fuse coordination, high-side gate drive and loop stability. Check the reverse brownout pulse and dump resistor thermals.',
    'Validate the shared bore, EMI, strain relief and cable bends beyond the straight section. Qualify head return current separately. Verify real plug envelopes, USB and GPIO46 boot behavior.'],
    manifest='pcb/exports/gate2_sha256.json',manifest_sha256=sha(lock),sha256=m)
publish(final,status)
print(status['status'],validate(root,read(lock)),'SHA-256 entries',sha(lock))

