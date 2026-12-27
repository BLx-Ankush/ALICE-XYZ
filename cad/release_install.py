"""Publish the stage while preserving every untouched BRep payload and camera."""
from release_stage import *
import zipfile
from precision_delta import proof
import precision_publish as pub
def unchanged():
    new=STAGE/FULL.name
    temp=STAGE/'payload.tmp'
    keys=set(read(B/'changes.json'))
    def table(z):
        data=ET.fromstring(z.read('Document.xml'))
        return {o.get('name'):o.find('.//Part').get('file') for o in data.findall('ObjectData/Object') if o.find('.//Part') is not None}
    with zipfile.ZipFile(PRIOR) as old,zipfile.ZipFile(new) as src,zipfile.ZipFile(temp,'w') as dst:
        a,b=table(old),table(src)
        copy={b[n]:a[n] for n in a if n not in keys}
        for item in src.infolist():
            dst.writestr(item,old.read(copy[item.filename]) if item.filename in copy else src.read(item))
    temp.replace(new)
    before,after=proof(PRIOR),proof(new)
    assert {k for k in after if after[k]!=before.get(k)}==keys
    p=load(new)
    old=load(PRIOR)
    for n,s in p.items():
        assert s.isValid(),n
        if n not in keys:
            assert max(abs(fitbox(s)-fitbox(old[n])))<1e-6 and (s.CenterOfGravity-old[n].CenterOfGravity).Length<1e-6,n
    print('byte identical',len(p)-len(keys),sha(new),flush=True)
def install():
    colors=read(B/'colors.json')
    p=load(STAGE/FULL.name)
    pub.C=colors
    pub.STAGE=STAGE
    assert set(p)==set(colors)
    subs=list((CAD/'subassemblies').glob('*.FCStd'))
    for path in subs:
        keys=set(load(path))
        if 'Pelvis' in path.name:keys.update(['loom_hip_L','loom_hip_R'])
        if 'Arms' in path.name:keys.update(['loom_arm_L','loom_arm_R'])
        model={}
        for k in sorted(keys):
            s=p[k].copy()
            if path.name.startswith(('ALICE_Torso','ALICE_Stewart')):s.translate(V(0,0,-231.05))
            model[k]=s
        pub.save(path,model)
        assert set(load(STAGE/path.name))==keys
    for path in [FULL,*subs]:
        assert sha(path) in (sha(BASE/path.relative_to(ROOT)),sha(STAGE/path.name)),path
    write(OUT/'gate1_status.json',dict(assembly_sha256=sha(STAGE/FULL.name),status='REVERIFYING',FREEZE_READY_FOR_GATE2=False))
    for path in [FULL,*subs]:
        shutil.copyfile(STAGE/path.name,B/'approved.tmp')
        (B/'approved.tmp').replace(path)
    a.mass_geometry({k:(s,colors[k]['color_key']) for k,s in p.items()})
    for k in read(B/'changes.json'):
        s=p[k]
        s.exportStl(str(OUT/'standing_neutral_stl'/(k+'.stl')),.025 if 'horn' in k else .12)
    write(OUT/'standing_neutral_stl/part_colors.json',colors)
    print('installed',sha(FULL),flush=True)
if __name__=='__main__':
    if 'install' in sys.argv:install()
    else:unchanged()
