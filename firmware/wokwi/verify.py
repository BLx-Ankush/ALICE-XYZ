"""Headless Gate 3 fixture compiler and evidence runner. Never passes secrets on argv."""
from pathlib import Path
import argparse, gzip, hashlib, json, re, subprocess, sys
from trace import analyze
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0,str(ROOT))
from alice_paths import build_env
CLI = Path.home()/'.wokwi/bin/wokwi-cli.exe'
BUILD = ROOT/'.cache/platformio/build'
CACHE = ROOT/'.cache/woktest'
CACHE.mkdir(parents=True,exist_ok=True)
ENV = build_env()
ENV.pop('WOKWI_CLI_TOKEN',None)
ENV.pop('WOKWI_TOKEN',None)
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def token():
    for line in (HERE.parent/'.env').read_text(encoding='utf-8-sig').splitlines():
        key,_,value=line.partition('=')
        if key.strip()=='WOKWI_CLI_TOKEN' and value.strip():
            return value.strip().strip(chr(34)+chr(39))
    raise RuntimeError('Wokwi credential unavailable')
def compile_chips():
    for source in sorted((HERE/'chips').glob('*.chip.c')):
        target=source.with_suffix('.wasm')
        result=subprocess.run([CLI,'chip','compile',str(source),'-o',str(target)],cwd=CACHE,
                              env=ENV,text=True,capture_output=True,timeout=120)
        if result.returncode or not target.read_bytes().startswith(b'\0asm'):
            raise RuntimeError(result.stdout+result.stderr)
        print('compiled',target.name,flush=True)
def run(name):
    pwd=HERE/name
    token_value=token()
    env={**ENV,'WOKWI_CLI_TOKEN':token_value}
    # All CLI output is captured before any display. Stream to sanitized evidence only.
    vcd=CACHE/(name+'.vcd')
    if vcd.exists():vcd.unlink()
    fw=BUILD/(name+'_wokwi')/'firmware.bin'
    files=[fw,fw.with_suffix('.elf'),pwd/'diagram.json',pwd/'wokwi.toml',pwd/'scenario.yaml']
    parts=json.loads((pwd/'diagram.json').read_text())['parts']
    for part in parts:
        if part['type'].startswith('chip-'):
            files.extend(sorted((HERE/'chips').glob(part['type'][5:]+'.chip.*')))
    hashes={str(f.relative_to(ROOT).as_posix()):digest(f) for f in files}
    argv=[CLI,'.','--timeout','8000','--scenario','scenario.yaml','--vcd-file',str(vcd)]
    try:
        proc=subprocess.run(argv,cwd=pwd,env=env,capture_output=True,timeout=300)
        code=proc.returncode
        out=proc.stdout+proc.stderr
    except subprocess.TimeoutExpired as exc:
        code=124
        out=(exc.stdout or b'')+(exc.stderr or b'')+b'\nwall clock timeout'
    log=out.decode('utf8','replace').replace(token_value,'[redacted]').replace('\r','')
    log=re.sub(r'\x1b\[[\d;]*m','',log)
    print(log[:1600],flush=True)
    (pwd/'serial.log').write_text(log,encoding='utf8')
    return evaluate(name,code,hashes)
def evaluate(name,code,hashes):
    pwd=HERE/name
    vcd=CACHE/(name+'.vcd')
    log=(pwd/'serial.log').read_text(encoding='utf8')
    # Wokwi emits status lines as soon as a substring matches, even mid-UART line.
    serial=re.sub(r'\n+\[ALICE [^\n]*\n+', '',log)
    expected=re.findall(r"wait-serial: '(.+)'",(pwd/'scenario.yaml').read_text())
    times=re.findall(('CLIFF BRAKE' if name=='pelvis' else 'MIC TURN')+r'\s+us=(\d+)',serial)
    timing=bool(times and max(map(int,times)) < (40000 if name=='pelvis' else 50000))
    passed=code==0 and all(key in serial for key in expected) and timing
    trace={}
    if vcd.exists():
        (pwd/'trace.vcd.gz').write_bytes(gzip.compress(vcd.read_bytes(),mtime=0))
        try:
            trace=analyze(vcd,name)
            trace['sha256']=digest(pwd/'trace.vcd.gz')
        except ValueError as exc:
            trace={'error':str(exc)}
    if name=='pelvis':
        margin=re.search(r'MARGIN_X2=(\d+)',serial)
        chip_margin=int(margin[1])/2 if margin else None
        proof=(trace.get('ping_ids')==list(range(1,6))
               and margin and abs(int(margin[1])/2-trace['cliff_stop']['wheel_margin_mm'])<.7
               and 'APPROACH_MM_S=350' in serial
               and trace['optics']['max_clock_error_us']<1
               and 16700<=trace['optics']['full_drop_frame_us']<=33400
               and all(v is not None and 0<v<=4000 for k in ['frame','pickup'] for v in trace[k+'_to_brakes_us'])
               and trace['cliff_stop']['pipeline_us']<=45000 and trace['cliff_stop']['brakes_held']
               and trace['cliff_stop']['residual_m_s']<=1e-10 and trace['cliff_stop']['wheel_margin_mm']>0
               and trace['kickstand_requested'] and trace['torque_disabled'])
    else:
        proof=(trace.get('ping_ids')==list(range(11,27))
               and 0<(trace.get('mic_to_positive_yaw_and_perk_packet_us') or 0)<50000
               and trace['hungry_amber'] and trace['hungry_droop']
               and trace['speaker_enabled_on_pet'] and trace['dual_oled_happy'] and trace['dual_oled_hungry']
               and trace['pet_antenna_wiggle'] and trace['fold_packets']>0)
    passed=bool(passed and proof)
    report=dict(cli_exit=code,serial_markers=expected,latency_us=list(map(int,times)),virtual_pass=passed,
        vcd_saved=vcd.is_file(),logic_analyzer=trace,sha256=hashes,serial_sha256=digest(pwd/'serial.log'))
    if name=='pelvis':report['chip_stop']=dict(margin_mm=chip_margin,zero_speed='ZERO SPEED BEFORE EDGE' in serial,
        method='2 kHz Wokwi integrator, both brake GPIOs, margin quantized in 0.5 mm steps')
    stats=re.search(r'TICKS=(\d+) ELAPSED_US=(\d+) MAX_US=(\d+)(?: MISSED=(\d+))?',serial)
    if stats:
        report.update(ticks=int(stats[1]),elapsed_us=int(stats[2]),max_interval_us=int(stats[3]),
                      frequency_hz=round(1e6*int(stats[1])/int(stats[2]),4),
                      missed=int(stats[4]) if stats[4] else None)
    print(name,'VCD',trace,'verified',passed,flush=True)
    (pwd/'evidence.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    return passed
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=['compile','pelvis','torso','all'],default='all',nargs='?')
    action=parser.parse_args().action
    if action in ('compile','all'):compile_chips()
    targets=['pelvis','torso'] if action=='all' else [] if action=='compile' else [action]
    sys.exit(0 if all([run(t) for t in targets]) else 1)

