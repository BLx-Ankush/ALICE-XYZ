from pathlib import Path
import json,re,os,sys,uuid,copy,functools
D=Path(__file__).resolve().parent
ROOT=D.parent
B=D/'pelvis_power_board'
T=ROOT/'.cache/board1'
E=D/'exports'
name='alice_pelvis_power'
lib=Path(os.environ['KICAD10_SYMBOL_DIR'])
sys.path.insert(0,str(T/'vendor'))
import sexpdata as sex
S=sex.Symbol
def allof(obj,key):return [x for x in obj if type(x)==list and str(x[0])==key]
def one(obj,key,default=None):return next(iter(allof(obj,key)),default)
@functools.lru_cache(None)
def library(k):
    return ((B if k=='ALICE_B' else lib)/(k+'.kicad_sym')).read_text(encoding='utf8').split('\n\t(symbol "')[1:]
@functools.lru_cache(None)
def sym(lid):
    k,n=lid.split(':')
    raw=next((v for v in library(k) if v.startswith(n+'"')),None)
    assert raw,lid
    v=sex.loads('(symbol "'+raw.split('\n\t)')[0]+')')
    if one(v,'extends'):
        base=copy.deepcopy(sym(k+':'+one(v,'extends')[1]))
        for p in allof(v,'property'):
            if any(q[1]==p[1] for q in allof(base,'property')):
                q=next(q for q in allof(base,'property') if q[1]==p[1])
                base[base.index(q)]=p
            else:base.append(p)
        v=base
    for sub in allof(v,'symbol'):sub[1]=n+'_'+sub[1].rsplit('_',2)[-2]+'_'+sub[1].split('_')[-1]
    v[1]=lid
    return v
def pins(v):return [p for u in allof(v,'symbol') for p in allof(u,'pin')]
def inspect():
    for lid in 'Regulator_Switching:AP63205WU Sensor_Energy:INA226 Interface_CAN_LIN:SN65HVD230 74xGxx:74AHCT1G126 74xGxx:74LVC1G125 Comparator:LMV331 Reference_Voltage:LM4040DBZ-2.5 Device:D_TVS Transistor_FET:Q_NMOS_GDS Connector_Generic:Conn_01x22'.split():
        v=sym(lid)
        print(lid,[p[2] for p in allof(v,'property') if p[1]=='Footprint'], ' '.join(one(p,'number')[1]+one(p,'name')[1] for p in pins(v)))

def uid(s):return str(uuid.uuid5(uuid.NAMESPACE_URL,'ALICE/Board1/'+s))
def build():
    from design import parts
    import ltc_symbol
    ltc_symbol.generate(B)
    project=json.loads((lib.parent/'template/kicad.kicad_pro').read_text())
    project['board']['design_settings']['rules'].update(min_clearance=.16,min_track_width=.16,min_via_diameter=.55,min_through_hole_diameter=.2,min_hole_clearance=.2,min_hole_to_hole=.25,min_copper_edge_clearance=.4)
    project['net_settings']['classes']=[dict(name='Default',clearance=.16,track_width=.18,via_diameter=.55,via_drill=.25,wire_width=6,bus_width=12,diff_pair_width=.2,diff_pair_gap=.2,diff_pair_via_gap=.25,microvia_diameter=.3,microvia_drill=.1)]
    (B/(name+'.kicad_pro')).write_text(json.dumps(project,indent=2))
    for kind,k,extra,ext in [('sym','lid','SYMBOL','.kicad_sym'),('fp','fp','FOOTPRINT','.pretty')]:
        libs=sorted(set(e[k].split(':')[0] for e in parts.values() if e[k]))
        (B/(kind+'-lib-table')).write_text('('+kind+'_lib_table (version 7)\n'+'\n'.join(f'(lib (name "{l}")(type "KiCad")(uri "$'+'{KICAD10_'+extra+'_DIR}/'+l+ext+'")(options "")(descr ""))' for l in libs)+')\n')
    table=B/'sym-lib-table'
    table.write_text(table.read_text().replace('${KICAD10_SYMBOL_DIR}/ALICE_B','${KIPRJMOD}/ALICE_B'))
    root=uid('root')
    doc=[f'(kicad_sch (version 20250114)(generator "eeschema")(uuid {root})(paper "A0")(title_block (title "ALICE    /    PELVIS POWER + LOCOMOTION")(rev "C  •  ENGINEERING REVIEW")(company "Board 01    |    Gate 2A"))(lib_symbols']
    for lid in sorted({v['lid'] for v in parts.values()}):doc.append(sex.dumps(sym(lid)))
    doc.append(')')
    def title(x,y,label,size):
        doc.append(f'(text "{label}" (exclude_from_sim no)(at {x} {y} 0)(effects(font(size {size} {size})(bold yes))(justify left))(uuid {uid(label)}))')
    title(23,22,'ALICE     /     01     +     PELVIS POWER   &   LOCOMOTION',5)
    title(23,31,'4S LiFePO4     /     1 Mbps TWAI + STS     /     SPI2 IMU     /     400 kHz ToF     /     REVIEW ONLY',2)
    groups=['POWER','BRAKE','BUCK','SENSE','CAN','SERVO','WHEEL','RANGE','SPINE','SERVICE','DRIVE','LOOP','BANK','BULK','FLAGS']
    for idx,g in enumerate(groups):
        x0=23+(idx%4)*289
        y0=59+idx//4*190
        title(x0,y0,str(idx+1).zfill(2)+'     /     '+g,3)
        info=['16 AWG   >   20 A   >   PMOS   >   2 mOhm   >   MOTOR','External 2 ohm load   /   TVS backup','Series Schottky   /   5 V at 2 A','0x40   /   3.3 V alert   /   IMU mezzanine','120 ohm termination at trunk','5 V transmit   /   3.3 V receive','External controllers   /   3.3 V logic','Shared bus   /   four independent enables','Direct S3   /   3.3 V', 'Bench port   /   EN and boot','11.6 V synchronous','Feedback and compensation','Motor bulk and leg output','Servo and logic banks','Source references']
        title(x0+80,y0+0.8,info[idx],1.65)
        entries=[(r,d) for r,d in parts.items() if ('FLAGS' if r.startswith('#') else d['group'])==g]
        if g=='SPINE':entries.sort(key=lambda e:e[0]!='U8')
        print(g,len(entries),end=' ')
        for j,(r,d) in enumerate(entries):
            col=j%4;row=j//4
            if g in ("SPINE","DRIVE"):row+=1 if j>=4 else 0
            x=round((x0+32+71*col)/1.27)*1.27
            y=round((y0+27+34*row+(26 if g in ("SPINE","DRIVE") and j<4 else 0))/1.27)*1.27
            if g=="SPINE" and j==4:y+=7.62
            lid=d['lid'];v=sym(lid)
            ident=uid(r)
            d['path']=f'/{root}/{ident}'
            u=[f'(symbol(lib_id "{lid}")(at {x:.3f} {y:.3f} 0)(unit 1)(exclude_from_sim no)(in_bom yes)(on_board yes)(dnp no)(uuid {ident})']
            if r=="R5":u[0]=u[0].replace("(dnp no)","(dnp yes)")
            h=max([abs(one(p,'at')[2]) for p in pins(v)]+[2.54])+5.08
            for m,(key,value) in enumerate(zip(['Reference','Value','Footprint','Datasheet'],[r,d['value'],d['fp'],next((q[2] for q in allof(v,'property') if q[1]=='Datasheet'),'')])):
                if m==3:d["ds"]=value
                hide='(hide yes)' if m>1 or (r.startswith('#') and not m) else ''
                u.append(f'(property "{key}" {json.dumps(value)} (at {x:.3f} {y-h-6.35+m*2.54:.3f} 0){hide}(effects(font(size 1.27 1.27))))')
            d['pininfo']={}
            for p in pins(v):
                num=one(p,'number')[1];pid=ident+num
                d['pininfo'][num]=[one(p,'name')[1],str(p[1])]
                u.append(f'(pin "{num}"(uuid {uid(pid)}))')
                _,dx,dy,angle=one(p,'at')
                xx=round(x+dx,4);yy=round(y-dy,4);n=d['nets'][num]
                if not n:
                    doc.append(f'(no_connect(at {xx} {yy})(uuid {uid("nc"+pid)}))')
                    continue
                ex=round(xx+{0:-3.81,180:3.81}.get(angle,0),4)
                ey=round(yy+{90:3.81,270:-3.81}.get(angle,0),4)
                doc.append(f'(wire(pts(xy {xx} {yy})(xy {ex} {ey}))(stroke(width 0)(type default))(uuid {uid("w"+pid)}))')
                doc.append(f'(label "{n}"(at {ex} {ey} {180 if angle==0 else 0})(effects(font(size 1 1))(justify {"right" if angle==0 else "left"} bottom))(uuid {uid("l"+pid)}))')
            if '-1MP_' in d['fp'] and 'JST' in d['fp']:
                pass
            u.append(f'(instances(project "{name}"(path "/{root}"(reference "{r}")(unit 1)))))')
            doc.extend(u)
    title(890,629,'16     /     INTEGRATION NOTES',3)
    for i,t in enumerate([
        'Board 01    /    1.60 mm finished    /    70 um Cu on each side',
        'J1     Pack via F1, Q1 and R2 to raw motor bus',
        'J3     External 2 ohm braking load required for the active clamp',
        'J4 / J16    +TRUNK / return     J17    CAN pair',
        'J5     Motor on pin 1 and 11.6 V on pin 5',
        'J6     Motor on pin 5 and 11.6 V on pin 1',
        'J7     Regulated kickstand supply and shared STS data',
        'J15   Open-lid service only. VBUS sensing only.',
        'R5     Leave unpopulated for boot strap review',
        'Full mating pin order and checks in PINOUT_BOARD1.md',
        'Virtual review only. Thermal and bench qualification pending.'
    ]):title(890,646+11*i,t,2.1)
    doc.append('(sheet_instances(path "/"(page "1")))(embedded_fonts no))')
    (B/(name+'.kicad_sch')).write_text('\n'.join(doc),encoding='utf8')
    (T/'design.json').write_text(json.dumps(parts,indent=1))
if __name__=='__main__':build()
