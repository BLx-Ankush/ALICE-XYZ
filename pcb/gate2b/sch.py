from pathlib import Path
import json,re,os,sys,uuid,copy,functools
from context2 import *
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

def uid(s):return str(uuid.uuid5(uuid.NAMESPACE_URL,f'ALICE/Board{idx}/'+s))
def build():
    from board import parts,titletext,groups
    import ltc_symbol
    if not head:
        ltc_symbol.generate(B)
        f=B/'ALICE_B.kicad_sym'
        # Stock MAX98357A pad 17 has no electrical type. It is a ground pad.
        audio=next(v for v in library('Audio') if v.startswith('MAX98357A"')).split('\n\t)')[0]
        assert audio.count('(pin unspecified line')==1
        f.write_text(f.read_text().rstrip()[:-1]+'\n\t(symbol "'+audio.replace('(pin unspecified line','(pin power_in line')+'\n\t)\n)\n')
        from window_supply import symbol
        symbol(B)
    project=json.loads((lib.parent/'template/kicad.kicad_pro').read_text())
    project['board']['design_settings']['rules'].update(min_clearance=.16,min_track_width=.16,min_via_diameter=.55,min_through_hole_diameter=.2,min_hole_clearance=.2,min_hole_to_hole=.25,min_copper_edge_clearance=.4)
    project['net_settings']['classes']=[dict(name='Default',clearance=.16,track_width=.18,via_diameter=.55,via_drill=.25,wire_width=6,bus_width=12,diff_pair_width=.2,diff_pair_gap=.2,diff_pair_via_gap=.25,microvia_diameter=.3,microvia_drill=.1)]
    (B/(name+'.kicad_pro')).write_text(json.dumps(project,indent=2))
    for kind,k,extra,ext in [('sym','lid','SYMBOL','.kicad_sym'),('fp','fp','FOOTPRINT','.pretty')]:
        libs=sorted(set(e[k].split(':')[0] for e in parts.values() if e[k]))
        (B/(kind+'-lib-table')).write_text('('+kind+'_lib_table (version 7)\n'+'\n'.join(f'(lib (name "{l}")(type "KiCad")(uri "$'+'{KICAD10_'+extra+'_DIR}/'+l+ext+'")(options "")(descr ""))' for l in libs)+')\n')
    table=B/'sym-lib-table'
    table.write_text(table.read_text().replace('${KICAD10_SYMBOL_DIR}/ALICE_B','${KIPRJMOD}/ALICE_B'))
    tag='03C' if idx==4 else '0'+str(idx)
    root=uid('root')
    doc=[f'(kicad_sch (version 20250114)(generator "eeschema")(uuid {root})(paper "A0")(title_block (title "ALICE    /    {titletext}")(rev "A  •  ENGINEERING REVIEW")(company "Board {tag}    |    Gate 2B"))(lib_symbols']
    if idx==2:doc[0]=doc[0].replace('rev "A','rev "B')
    for lid in sorted({v['lid'] for v in parts.values()}):doc.append(sex.dumps(sym(lid)))
    doc.append(')')
    def title(x,y,label,size):
        doc.append(f'(text "{label}" (exclude_from_sim no)(at {x} {y} 0)(effects(font(size {size} {size})(bold yes))(justify left))(uuid {uid(label)}))')
    title(23,22,f'ALICE     /     {tag}     +     {titletext}',5)
    title(23,33,'GATE 2B      /      ENGINEERING REVIEW       /       PIN AND ASSEMBLY INFORMATION IN COMPANION NOTES',2)
    groups=list(groups.items())
    for seq,(g,info) in enumerate(groups):
        x0=23+(seq%4)*289
        y0=59+seq//4*190
        title(x0,y0,str(seq+1).zfill(2)+'    /    '+g,3)
        title(x0+85,y0+0.8,info,1.65)
        entries=[(r,d) for r,d in parts.items() if d['group']==g]
        if g=='SPINE':entries.sort(key=lambda e:e[0]!='U8')
        print(g,len(entries),end=' ')
        for j,(r,d) in enumerate(entries):
            col=j%4;row=j//4
            if g in ("SPINE","DRIVE"):row+=1 if j>=4 else 0
            x=round((x0+32+71*col)/1.27)*1.27
            y=round((y0+27+34*row+(26 if g in ("SPINE","DRIVE") and j<4 else 0))/1.27)*1.27
            if g=="SPINE" and j==4:y+=7.62
            if idx==2 and g=="DRIVE" and r=="U10":y-=2.54
            lid=d['lid'];v=sym(lid)
            ident=uid(r)
            d['path']=f'/{root}/{ident}'
            u=[f'(symbol(lib_id "{lid}")(at {x:.3f} {y:.3f} 0)(unit 1)(exclude_from_sim no)(in_bom yes)(on_board yes)(dnp no)(uuid {ident})']
            if d.get("dnp"):u[0]=u[0].replace("(dnp no)","(dnp yes)")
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
    assert all('path' in d for d in parts.values())
    doc.append('(sheet_instances(path "/"(page "1")))(embedded_fonts no))')
    (B/(name+'.kicad_sch')).write_text('\n'.join(doc),encoding='utf8')
    (T/'design.json').write_text(json.dumps(parts,indent=1))
if __name__=='__main__':build()
