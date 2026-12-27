from precision_publish import *
import knee_service as ks
from precision_delta import proof
BACK=TMP/'before_service'
BACK.mkdir(exist_ok=True)
pel=CAD/'subassemblies/ALICE_Pelvis_And_Legs.FCStd'
def stage():
    if not (BACK/FULL.name).exists():
        for f in [FULL,pel,*OUT.glob('*.json'),*DIR.glob('*.json'),DIR/'pair_distances.csv']:
            shutil.copyfile(f,BACK/f.name)
    p=load(BACK/FULL.name)
    prev=p.copy()
    ks.neutral(p)
    names=[n for n in p if p[n] is not prev[n]]
    for n in names:
        print(n,p[n].Volume,p[n].isValid(),flush=True)
        assert p[n].isValid() and len(p[n].Solids)==1
    write(BACK/'changes.json',names)
    for path in [FULL,pel]:
        src=BACK/path.name
        keys=load(src)
        save(path,{n:p[n] for n in keys})
        tmp=TMP/'cable.tmp'
        with zipfile.ZipFile(src) as orig,zipfile.ZipFile(STAGE/path.name) as changes,zipfile.ZipFile(tmp,'w') as dst:
            for item in orig.infolist():
                data=orig.read(item)
                if item.filename=='Document.xml':
                    tree=ET.fromstring(data)
                    other=ET.fromstring(changes.read(item.filename))
                    for node in tree.findall('ObjectData/Object'):
                        n=node.get('name')
                        if n in names:
                            ref=other.find(f"ObjectData/Object[@name='{n}']")
                            node[:]=list(ref)
                    data=ET.tostring(tree,encoding='utf-8',xml_declaration=True)
                if item.filename.split('.')[0] in names and '.Shape.' in item.filename:
                    if item.filename not in changes.namelist():continue
                    data=changes.read(item.filename)
                dst.writestr(item,data)
            for f in set(changes.namelist())-set(orig.namelist()):
                if f.split('.')[0] in names and '.Shape.' in f:dst.writestr(f,changes.read(f))
        tmp.replace(STAGE/path.name)
        a,b=proof(src),proof(STAGE/path.name)
        assert set(a)==set(b) and {n for n in a if a[n]!=b[n]}==set(names)
    print('stage ready',sha(STAGE/FULL.name),flush=True)
def promote():
    p=load(STAGE/FULL.name)
    assert sha(FULL)==sha(BACK/FULL.name)
    assert all(s.isValid() for s in p.values())
    for f in [pel,FULL]:
        shutil.copyfile(STAGE/f.name,TMP/'promoting.tmp')
        (TMP/'promoting.tmp').replace(f)
    assembly.mass_geometry({k:(s,C[k]['color_key']) for k,s in p.items()})
    for n in read(BACK/'changes.json'):p[n].exportStl(str(OUT/'standing_neutral_stl'/(n+'.stl')),.15)
    print('saved',sha(FULL),flush=True)
if __name__=='__main__':
    if 'promote' in sys.argv:promote()
    else:stage()
