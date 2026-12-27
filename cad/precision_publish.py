"""Stage and install validated Gate 1 geometry. No client or board configuration writes."""
from audit_gate1_zero_gap_freeze import *
import xml.etree.ElementTree as ET
import zipfile,shutil
import build_pass1a_base_torso as cad
import build_pass1b_arms as assembly
PRE=TMP/'before'
STAGE=TMP/'stage'
STAGE.mkdir(exist_ok=True)
C=read(OUT/'standing_neutral_stl/part_colors.json')
def updated():
    p=load(TMP/'upgrade.FCStd')
    for k in read(TMP/'changes.json'):
        s=Part.Shape()
        s.read(str(TMP/(k+'.brp')))
        p[k]=s
    return p
def save(path,p):
    target=STAGE/path.name
    cad.save_fcstd(target,path.stem,{k:(s,C[k]['color_key']) for k,s in p.items()})
    with zipfile.ZipFile(path) as src:
        view=ET.fromstring(src.read('GuiDocument.xml')).find('Camera').attrib
    temp=STAGE/'camera.tmp'
    with zipfile.ZipFile(target) as src,zipfile.ZipFile(temp,'w') as dst:
        for item in src.infolist():
            data=src.read(item)
            if item.filename=='GuiDocument.xml':
                root=ET.fromstring(data)
                root.find('Camera').attrib=view
                data=ET.tostring(root,encoding='utf-8',xml_declaration=True)
            dst.writestr(item,data)
    temp.replace(target)
    print(target,len(p),flush=True)

def subs(p):
    for f in (CAD/'subassemblies').glob('*.FCStd'):
        keys=set(load(f))
        local=f.name.startswith(('ALICE_Torso','ALICE_Stewart'))
        if 'Pelvis' in f.name:
            keys.update(k for k in p if k.startswith(('thigh_','shank_','wheel_','knee_')))
        if 'Stewart' in f.name:keys.update(['head_camera_seat_L','head_camera_seat_R'])
        if 'Torso' in f.name:keys.add('carry_arch')
        delta=V(0,0,-231.05 if local else 0.)
        model={}
        for n in sorted(keys):
            s=p[n].copy()
            s.translate(delta)
            model[n]=s
        save(f,model)
def install():
    p=load(STAGE/FULL.name)
    if set(p)!=set(C) or any(not s.isValid() for s in p.values()):raise ValueError('Invalid part coverage')
    if sha(FULL) not in (sha(STAGE/FULL.name),'208584bde74ee836d2e32caaffeb60a47396c3c52a7df9502f4162a955bce25b'):
        raise ValueError('Assembly changed during staging')
    for f in [FULL,*list((CAD/'subassemblies').glob('*.FCStd'))]:
        shutil.copyfile(STAGE/f.name,TMP/'promoting.tmp')
        (TMP/'promoting.tmp').replace(f)
    assembly.mass_geometry({k:(s,C[k]['color_key']) for k,s in p.items()})
    for k in read(TMP/'changes.json'):
        s=p[k]
        s.exportStl(str(OUT/'standing_neutral_stl'/(k+'.stl')),.15)
    print('Installed',sha(FULL))
if __name__=='__main__':
    if 'install' in sys.argv:install()
    else:
        p=updated()
        save(FULL,p)
        subs(p)

