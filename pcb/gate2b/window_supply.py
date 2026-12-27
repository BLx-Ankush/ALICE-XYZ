"""LT8210FE Rev B pp. 3, 12–13, 25, 31–32. 38 leads plus exposed GND."""
from io_blocks import *
from pathlib import Path
pin_names='EN/UVLO MODE2 MODE1 SYNC/SPRD PWGD RT GND VDD SS IMON VC1 VC2 FB2 FB1 NC VOUT NC SNSN2 SNSP2 TG2 SW2 BST2 NC BG2 PGND BG1 GATEVCC EXTVCC NC BST1 SW1 TG1 SNSN1 SNSP1 NC VINP DG VIN GND'.split()
fp='Package_SO:HTSSOP-38-1EP_4.4x9.7mm_P0.5mm_EP2.74x4.75mm'
def symbol(folder):
    f=folder/'ALICE_B.kicad_sym'
    doc=f.read_text().rstrip()[:-1]
    doc+='\n\t(symbol "LT8210FE"(pin_names(offset 1.27))(exclude_from_sim no)(in_bom yes)(on_board yes)'
    for i,(k,value) in enumerate(zip(['Reference','Value','Footprint','Datasheet'],['U','LT8210FE',fp,'https://www.analog.com/media/en/technical-documentation/data-sheets/lt8210.pdf'])):
        doc+=f'(property "{k}" "{value}"(at 0 {31.75-i*2.54:.2f} 0)(effects(font(size 1.27 1.27))))'
    doc+='(symbol "LT8210FE_0_1"(rectangle(start -12.7 26.67)(end 12.7 -26.67)(stroke(width 0.254)(type default))(fill(type background))))(symbol "LT8210FE_1_1"'
    for n,key in enumerate(pin_names,1):
        x,a,y=(-16.51,0,22.86-2.54*(n-1)) if n<=19 else (16.51,180,22.86-2.54*(39-n))
        ty='no_connect' if key=='NC' else 'power_in' if key in ('GND','PGND','VIN','VINP') else 'power_out' if key in ('GATEVCC','VDD') else 'output' if key in ('TG1','TG2','BG1','BG2','DG','PWGD') else 'passive'
        doc+=f'(pin {ty} line (at {x} {y:.3f} {a})(length 3.81)(name "{key}" (effects(font(size 1.27 1.27))))(number "{n}" (effects(font(size 1.27 1.27)))))'
    f.write_text(doc+')\n\t)\n)')
def new_power():
    for r,x,y in [('J4',79.7,7.7),('J5',79.7,22.3),('J6',63,3.65),('J9',7,9),('C75',74.5,29.6),('R40',40.95,18.2),('R41',40.95,16.25)]:
        parts[r]['at']=(x,y,parts[r]['at'][2])
    stud='Mounting_Wuerth:Mounting_Wuerth_WP-SMRA-M3_L7mm_7466303_Horizontal'
    parts['C75']['at']=(74.5,29.6,90)
    parts['J9']['at']=(25.1,4.5,180)
    parts['J15']['at']=(14.0,6,0)
    del parts['J1']
    for n,x,net in [(1,47,M),(18,40,G)]:
        add('J'+str(n),'7466303 '+net,'Connector_Generic:Conn_01x01',stud,(x,5,90),[net],'CAN')
    j(14,'CAN trunk',(33.6,3.3,180),['CAN_H','CAN_L'],'CAN','GH','Horizontal')
    for n in list(parts):
        if parts[n]['group'] in ['DRIVE','LOOP'] and n not in ['Q3','Q4','R26','L2','C42','C43']:del parts[n]
    n=[M,'VDD_BB','VDD_BB',G,None,'RT',G,'VDD_BB','SOFT','IMON','VC1','VC2','FB_H','FB_L',None,'LSENSE',None,S,'LSENSE','TG2','SW_B','BST2',None,'BG2',G,'BG','DRV10','EXT',None,'BST1','SW11','TG','L_IN','SW11',None,M,None,M,G]
    assert len(n)==len(pin_names)==39
    add('U10','LT8210FE','ALICE_B:LT8210FE',fp,(46.7,21.2,0),n,'DRIVE')
    for r in ['Q3','Q4']:parts[r]['value']='SiRA12DP'
    for k,src,drain,x,gate in [('Q6','SW_B','LSENSE',69,'TG2'),('Q7',G,'SW_B',61.7,'BG2')]:
        d=parts['Q3'];add(k,d['value'],d['lid'],d['fp'],(x,24.5,0),[src]*3+[gate,drain],'DRIVE')
    parts['R26']['at']=(68.4,31,180)
    parts['L2'].update(at=(67.65,14.85,0),value='XAL1060-222MEC',nets={'1':'L_IN','2':'SW_B'})
    add('R45','2m 1W','Device:R',parts['R26']['fp'],(59.8,16.4,90),['SW11','L_IN'],'DRIVE')
    # 1.00 V feedback thresholds. Allow room for upper reference tolerance and braking ripple.
    for i,(val,x,y,s,t,back) in enumerate([
        ('88k7 0.1%',39,25,'FB_L',S,False),('10k 0.1%',39,27,'FB_L',G,False),
        ('104k 0.1%',39.8,21,'FB_H',S,False),('10k 0.1%',39.8,23,'FB_H',G,False),
        ('23k2',39.8,15,'RT',G,True),('68k1',41,30,'IMON',G,False),
        ('100k',53.35,24.8,'EXT',G,False),('38k3',44,28.4,'VC1','CP1',False),('46k4',48,28.4,'VC2','CP2',False)],46):
        res(i,val,(x,y,0),[s,t],'LOOP',back)
    for i,(val,x,y,s,t,back) in enumerate([('4u7 10V',44,19,'VDD_BB',G,True),('100n',39.8,19,'SOFT',G,True),('4n7',41,32,'IMON',G,False),
        ('4n7',44,30.4,'CP1',G,False),('330p',44,32.4,'VC1',G,False),('2n2',48,30.4,'CP2',G,False),('100p',48,32.4,'VC2',G,False),
        ('22u 25V X7R',48.5,20,'DRV10',G,True),('2u2 25V X7R',49,15.6,'BST1','SW11',True),('2u2 25V X7R',52,27,'BST2','SW_B',False),
        ('1u 25V',46,12,'+12V_TRUNK',G,False)],100):
        cap(i,val,(x,y,0),s,'LOOP' if i<107 else 'DRIVE',t,back,'C_1206_3216Metric' if i==107 else 'C_0805_2012Metric' if i==100 else 'C_0603_1608Metric')
    for i,x,y in [(1,50.0,17.65),(2,48.8,23.05)]:
        add('D'+str(i+7),'ES1BFL 100V 1A','Device:D','Diode_SMD:D_SOD-123F',(x,y,180 if i==2 else 0),['BST'+str(i),'DRV10'],'DRIVE',True)
    for i in range(60,67):parts['C'+str(i)]['value']='100u 25V polymer <=40mR'
    parts['R14']['at']=(36.2,10.5,0)
def wide(track,via):
    track(M,3.95,0,(47,3.4),(47,9.2),(52,9.2),(54.56,9.5),(54.56,11.86))
    track(M,1.65,0,(54.56,11.86),(51.1,11.86),(50.38,11.14))
    for x in (39,40,41,46,47,48):
        for y in (1.6,8.9):via(M if x>44 else G,x,y)
    track(G,3.8,0,(40,2.8),(40,7.2))
    track(G,2,0,(40,1.6),(40,8.9))
    track(M,1.95,0,(47,1.6),(47,3.4))
    track('SW11',2.22,0,(53.65,15.36),(53.65,18.9),(55.1,18.9))
    track('SW11',1.05,0,(52.65,15.32),(55.2,15.32),(55.2,18.45))
    track('SW11',3.1,0,(54.56,19.05),(59.8,19.36))
    track('L_IN',3,0,(59.8,13.44),(64.68,13.44))
    track('SW_B',2.5,0,(70.975,14.85),(70.975,16.3),(65.55,21.725),(65.55,24.65))
    track('SW_B',2.55,0,(62.4,24.05),(65.8,24.05))
    track('LSENSE',2.8,0,(69.72,24.5),(71.36,26.14),(71.36,31))
    track(S,2.65,0,(65.44,31),(64.7,31))
    for x in (64.45,65.25,66.05):
        for y in (30.25,31.1,31.95):via(S,x,y)
    track(M,1.2,1,(46,8.9),(48,8.9))
    track(S,2.25,1,(64.65,31),(68.5,31))
    track(S,2.85,1,(73.65,7.7),(73.65,50.3),(77.9,54.55))
    for y in [7.7,22.3]:track(S,1.8,1,(73.65,y),(79.7,y))
    track(S,2.1,1,(73.65,24.9),(68.5,24.9),(68.5,36.75),(59.1,36.75),(59.1,26.7))
    track(S,2.6,1,(73.65,43),(62.1,54.55),(16,54.55))
    for x,y,tag in [(37,17.3,'SW6'),(53,40,'SW5')]:
        track(tag,.57,0,(x-1.125,y),(x-3.4,y),(x-3.4,19 if y<20 else y))

