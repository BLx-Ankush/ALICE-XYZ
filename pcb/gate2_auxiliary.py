"""OCCT volume estimate and proposed cable section checks. Units mm and g."""
from verify_all_3boards_3d_fit import *
def mass(n,area):
    path=OUT/(n+'.step')
    ss=sorted(Part.read(str(path)).Solids,key=lambda s:-s.Volume)
    body=ss.pop(0).Volume
    # Bound copper by two solid sheets, including area lost to holes.
    rows={'laminate':body*.00195,'full_copper':area*.07*.00896,'mask_solder_plating':area*.00045}
    volumes={}
    for s in ss:
        v=s.Volume
        key='header' if (35<v<75 or 125<v<155) else 'passive_or_IC'
        volumes[key]=volumes.get(key,0)+v
    for k,v in volumes.items():rows[k]=v*(.0028 if k=='header' else .006)
    return dict(step_sha256=digest(path),g=rows,total_g=sum(rows.values()),substrate_mm3=body,component_mm3=volumes,solid_volumes_mm3=[round(x.Volume,3) for x in ss])
def weights():
    hub=mass('board3_head',42*28)
    touch=mass('board3_crown',15*12)
    add={n:s.Volume*(.00115 if n.startswith('M2') else .0086 if 'spring' in n else .0011) for n,(s,c) in fixtures()[0].items()}
    data=dict(hub=hub,crown=touch,accessories_g=add,estimated_hub_pass=hub['total_g']<=10,
        steel_screw_alternative_installed_g=hub['total_g']+touch['total_g']+sum(add.values())+sum(v*(7.9/1.15-1) for k,v in add.items() if k.startswith('M2')),hub_plus_crown_g=hub['total_g']+touch['total_g'],installed_estimate_g=hub['total_g']+touch['total_g']+sum(add.values()),
        assumptions=['10 g budget applies to populated hub. This is a volume estimate, pending weighing.','Laminate 1.95 g/cm3. Full 35 um copper coverage per face, 0.45 mg/mm2 for finish and solder. Header solids 2.8 g/cm3 effective. Other packages 6 g/cm3 including polymer capacitor.',
        'PA carrier, adhesive, strain relief and short flex coupon 1.1 g/cm3. Nylon M2 envelope 1.15, spring envelope 8.6. Excludes external plugs, wire runs, camera modules, displays, IMU and actuators.'])
    (OUT/'board3_mass_report.json').write_text(json.dumps(data,indent=2))
    print(data)
def section(name,od,wall,wires,flex):
    outer=tube(0,0,0,5,od/2,od/2-wall)
    shapes={'jacket':outer}
    for tag,x,y,d in wires:
        assert math.hypot(x,y)+d/2 < od/2-wall
        shapes[tag]=tube(x,y,0,5,d/2)
    for tag,y in flex:
        assert math.hypot(2.8,abs(y)+.15)<od/2-wall
        shapes[tag]=box(-2.8,y-.15,0,2.8,y+.15,5)
    checks={a+' / '+b:x.distToShape(y)[0] for (a,x),(b,y) in itertools.combinations(shapes.items(),2)}
    overlap=sum(volume(x,y) for x,y in itertools.combinations(shapes.values(),2))
    assert min(checks.values())>0 and overlap==0
    Part.makeCompound(list(shapes.values())).exportStep(str(OUT/(name+'_section.step')))
    return dict(OD_mm=od,wall_mm=wall,conductors_xy_OD_mm=wires,flex_5p6_by_0p3_at_y_mm=flex,minimum_gap_mm=min(checks.values()),overlap_mm3=overlap,clearances_mm=checks)
def packing():
    neck=[(name,x,y,1.05 if name in ['6V','GND','3V3'] else .85) for y,names in [(1.27,['6V','GND','SCK','MOSI']),(-1.27,['3V3','SDA','SCL','STS'])] for x,name in zip([-1.8,-.6,.6,1.8],names)]
    trunk=[('VBAT',-1.24,0,2.4),('GND',1.24,0,2.4),('CAN_H',-.44,1.62,.8),('CAN_L',.44,1.62,.8)]
    result=dict(neck=section('board3_neck',7.5,.4,neck,[('camera_L',-.24),('camera_R',.24)]),waist=section('board2_trunk',5.3,.15,trunk,[]),
        limits='Proposed straight jacket sections only. Verify jacket, flex tolerances, minimum dynamic bend, twist, terminations and high-speed return paths in the assembled loom. No cable threading or dynamic ribbon simulation implied.')
    (OUT/'board3_neck_packing.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':
    weights()
    packing()

