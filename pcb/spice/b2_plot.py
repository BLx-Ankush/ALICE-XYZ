"""Plot Gate 2B simulation results after running sim_board2_power.py."""
from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
import json, numpy as np
E=Path(__file__).resolve().parents[1]/'exports'
report=json.loads((E/'board2_power_transient_report.json').read_text())
c=report['cases']
im=Image.new('RGB',(1800,1210),'#f2f6f8')
d=ImageDraw.Draw(im)
navy='#17364d';teal='#007969';red='#b23a32';gray='#536974';amber='#ad581c';blue='#215b9d'
def text(x,y,s,n=22,b=False,col=navy,anchor='la'):
    f=ImageFont.truetype('C:/Windows/Fonts/'+('segoeuib' if b else 'segoeui')+'.ttf',n)
    d.text((x,y),s,font=f,fill=col,anchor=anchor)
text(58,32,'ALICE     /     02     +     TORSO POWER',44,True)
text(60,103,'KiCad ngspice.dll   •   Python Radau cross-check   •   Coupled averaged converters   •   Simulation only',24,False,gray)
text(1740,49,'VOLTAGE HOLD' if not report['modeled_pass'] else 'VOLTAGE PASS',32,True,red if not report['modeled_pass'] else teal,'ra')
def chart(x,heading,names,field,domain,span,ref,legends):
    d.rounded_rectangle((x,180,x+822,667),12,'white')
    text(x+28,201,heading,27,True)
    def X(v):return x+100+676*(v-domain[0])/(domain[1]-domain[0])
    def Y(v):return 544-268*(v-span[0])/(span[1]-span[0])
    for v in np.linspace(*span,5):
        d.line((X(domain[0]),Y(v),X(domain[1]),Y(v)),fill='#d8e3e5',width=2)
        text(x+87,Y(v),f'{v:.2f}',19,False,gray,'rm')
    for v in np.linspace(*domain,5):
        text(X(v),551,f'{v:.1f}',19,False,gray,'ma')
    d.line((X(domain[0]),Y(ref),X(domain[1]),Y(ref)),fill=red,width=2)
    text(X(domain[1]),Y(ref)+4 if ref<9.1 else Y(ref)-29,f'{ref:.2f} V target',19,True,red,'ra')
    for j,n in enumerate(names):
        f=E/f'board2_power_{n}.csv'
        values=np.genfromtxt(f,delimiter=',',names=True)
        times=values['time_s']*1000
        sel=(times>=domain[0])&(times<=domain[1])
        color=(blue,amber)[j]
        d.line([(X(v),Y(w)) for v,w in zip(times[sel],values['ng_'+field][sel])],fill=color,width=4)
        for v,w in list(zip(times[sel],values['radau_'+field][sel]))[::45]:
            d.ellipse((X(v)-4,Y(w)-4,X(v)+4,Y(w)+4),fill='white',outline=color,width=2)
        text(x+36+j*265,607,legends[j],22,True,color)
    text(x+775,607,'Time (ms)',20,False,gray,'ra')
chart(60,'10.2 V loaded    /    Upper servo header (V)',['combined_terminal','combined_terminal_hot_preload_lowref'],'servo_V',(1.8,3.0),(9.0,10.4),9.2,['Combined lift','Hot, preloaded, low ref'])
chart(917,'15.403 V trunk pulse    /    Servo output (V)',['brake_block','brake_max_highref'],'servo_local_V',(1.8,3.0),(11.3,11.8),11.65,['Nominal','High reference'])
text(62,681,'Lines show ngspice. Circles show Python Radau. Lift combines 10.74 A upper servo and 3 A micro loads with four 3 mΩ power joints.',21,False,gray)
rows=['combined_terminal','combined_terminal_hot_preload_lowref','combined_terminal_hot_highref','combined_terminal_hot_contact5','combined_max','brownout']
labels=['Loaded terminals   /   combined lift','Hot copper   /   preloaded micro, low reference','Hot copper   /   high reference','Stress   /   5 mΩ per joint, hot','Boundary   /   10.2 V open circuit, BMS held on','Recovery   /   7.5 V diagnostic']
d.rounded_rectangle((60,741,1740,1117),10,'white')
xpos=[94,815,1010,1205,1400,1688]
for j,k in enumerate(['Test case','Servo min','5 V min','3.3 V min','Trunk peak','Rail limits']):
    text(xpos[j],756,k,22,True,navy,'la' if j==0 else 'ra')
for z,n in enumerate(rows):
    a=c[n]['ngspice']
    vals=[a[k] for k in ['servo_min_V','logic_min_V','mcu_min_V','trunk_peak_A']]
    y=810+z*49
    text(xpos[0],y,labels[z],22)
    for j,v in enumerate(vals):
        text(xpos[j+1],y,f'{v:.4f} '+('A' if j==3 else 'V'),22,True,red if (j==0 and v<9) or (j==3 and v>36) else navy,'ra')
    ok=c[n]['meets_limits']
    text(xpos[5],y,'PASS' if ok else 'HOLD',22,True,teal if ok else red,'ra')
text(62,1143,'50 A terminal rating at 20 °C. The open-circuit case crosses the 10 V cutoff. Joint resistance and temperature rise require bench tests.',22,True,navy)
im.save(E/'board2_power_review.png')
im.resize((900,605)).save(E.parents[1]/'.cache/power2/preview.png')
