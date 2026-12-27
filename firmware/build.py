"""Build isolated production or Wokwi images. No upload targets."""
import json,sys,subprocess,os,shutil,re
from pathlib import Path
F=Path(__file__).resolve().parent
sys.path.insert(0,str(F.parent))
from alice_paths import build_env, CACHE_ROOT, PLATFORMIO_CORE_DIR
env=build_env()
pio=shutil.which("pio.exe") or str(Path.home()/".local/bin/pio.exe")
env.update(PLATFORMIO_DISABLE_PROGRESSBAR="true",PLATFORMIO_SETTING_ENABLE_TELEMETRY="no")
def build(target):
    assert target in ("pelvis","torso","pelvis_wokwi","torso_wokwi")
    board=target.split("_")[0]
    log=CACHE_ROOT/"g3"/(target+".log")
    log.parent.mkdir(parents=True,exist_ok=True)
    env["PLATFORMIO_BUILD_DIR"]=str(CACHE_ROOT/"platformio"/board/"build")
    project=F/(board+"_spine_fw")
    with log.open('wb') as out:
        run=subprocess.run([pio,"run","-e",target,"-j","3"],cwd=project,env=env,stdout=out,stderr=subprocess.STDOUT)
    text=log.read_text(errors='replace')
    print(target, text[-500:],flush=True)
    root=Path(env['PLATFORMIO_BUILD_DIR'])/target
    import hashlib
    if run.returncode==0:
        stage=CACHE_ROOT/'platformio'/'build'/target
        stage.mkdir(parents=True,exist_ok=True)
        for ext in ['.elf','.bin']:shutil.copyfile(root/('firmware'+ext),stage/('firmware'+ext))
    result=dict(exit=run.returncode,warnings=len(re.findall(r'(?im)\bwarning\s*:',text)),errors=len(re.findall(r'(?im)\berror\s*:',text)),platformio_core=str(PLATFORMIO_CORE_DIR),sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in root.glob("firmware.*") if p.suffix in (".elf",".bin")})
    inputs=[project/'platformio.ini',*sorted((project/'src').rglob('*')),*sorted((F/'shared_protocol').glob('*.h'))]
    result['sources']={p.relative_to(F.parent).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in inputs if p.is_file() and p.suffix in ('.cpp','.h','.ini')}
    result['pass']=run.returncode==result['warnings']==result['errors']==0 and len(result['sha256'])==2
    (F/'exports'/(target+'_build.json')).write_text(json.dumps(result,indent=2))
    return result['pass']
if __name__=='__main__':
    ok=[build(t) for t in (sys.argv[1:] or ['pelvis','torso','pelvis_wokwi','torso_wokwi'])]
    sys.exit(not all(ok))
