from pathlib import Path
import sys,os,subprocess
sys.path.insert(0,'.')
from alice_paths import *
tmp=CACHE_ROOT/'precision'
env=build_env()
env.update({k:str(tmp) for k in ['TEMP','TMP','TMPDIR','FREECAD_USER_HOME','APPDATA','LOCALAPPDATA','HOME','USERPROFILE','XDG_CONFIG_HOME','XDG_DATA_HOME','XDG_CACHE_HOME','MPLCONFIGDIR','PYTHONPYCACHEPREFIX']})
env.update(PYTHONUTF8='1',PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',VTK_SMP_MAX_THREADS='1',QT_QPA_PLATFORM='offscreen')
env['PYTHONPATH']=str(CAD)
exe=STUDIO_VENV_PYTHON if sys.argv[1]=='py' else 'C:/Program Files/FreeCAD 26.3/bin/python.exe'
sys.exit(subprocess.call([str(exe),'-B','-u',*sys.argv[2:]],cwd=ALICE_ROOT,env=env))
