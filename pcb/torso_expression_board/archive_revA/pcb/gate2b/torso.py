from io_blocks import *
titletext="TORSO    /    EXPRESSION + MANIPULATION"
groups={'CAN':'Four-wire trunk and removable 120R termination','DRIVE':'11.60 V synchronous servo rail','LOOP':'Feedback, soft start and compensation','SENSE':'1.5 mOhm shunt at R26 shared with U10','SERVO':'1 Mbps half-duplex, 5 V bus','MICRO':'6 V for antenna servos and wrists','LOGIC':'Filtered 5 V for LiDAR and audio','LDO':'3.3 V for MCU, microphones and head','SPINE':'WROOM-1-N8, internal flash','MIC':'Stereo pairs on synchronous receivers','AUDIO':'Bridge output to chest speaker','LIGHT':'Waist scanner and tummy diffuser','SERVICE':'Rear access and high-flex neck','BANK':'Bulk input and upper servo banks','BULK':'Micro and logic reservoirs','MOUNT':'M3, 85 x 65 mm'}
signals()
# Crop four unused MCU channels deliberately. Lock all assigned pins to module pad order.
for r,p in rev.parts.items():
    if p['group'] in ('DRIVE','LOOP'):take(r)
take('U1','SENSE',(60.5,30.8,90),[G,G,'IBAT_ALERT_N','SDA','SCL',A,G,S,S,'LSENSE'])
take('C4','SENSE',(56,31,0))
take('R5','SENSE',(53,35,0));parts['R5']['dnp']=True
for i,n in enumerate(['SDA','SCL']):res(17+i,'2k2',(18+i*2,43,90),[A,n],'SENSE',True)
j(1,'J_PELVIS_TRUNK',(47,7, -90),[M,G,'CAN_H','CAN_L'],'CAN','Nano')
for i,(tag,x,y) in enumerate([('ARM_L',76.5,45),('ARM_R',11.8,54),('STEWART_A',76.5,6),('STEWART_B',76.5,18)]):
    j(2+i,'J_'+tag,(x,y,0),[S,G,'STS_DATA'],'SERVO','Nano')
j(6,'J_HEAD_UMBILICAL',(45,15,0),[H,G,'SPI_SCK','SPI_MOSI',A,'SDA','SCL','STS_DATA'],'SERVICE','GH')
for i,x in enumerate([70,58]):j(16+i,'J_WRIST_'+'LR'[i],(x,60,0),[H,G,'STS_DATA'],'SERVO','GH')
# U11, U7. Nominal set points 6.00172 V and 5.00044 V.
for i,(x,y,n,rail,feed,g,top) in enumerate([(30,17,11,H,M,'MICRO','90k7'),(53,40,7,V,'VIN_ISO','LOGIC','73k9')]):
    sw='SW'+str(6-i)
    fb='FB'+str(6-i)
    boost='BST'+str(6-i)
    add('U'+str(n),'TPS54302','Regulator_Switching:TPS54302','Package_TO_SOT_SMD:SOT-23-6',(x,y,0),[G,sw,feed,fb,None,boost],g)
    add('L'+str(3-2*i),'10uH Isat 5A','Device:L','Inductor_SMD:L_6.3x6.3_H3',(x-6.8,y,0),[rail,sw],g)
    res(40+i*2,top+' 0.1%',(x+4.2,y+2.4,0),[rail,fb],g)
    res(41+i*2,'10k 0.1%',(x+4.2,y+.4,0),[fb,G],g)
    cap(81+i*6,'100n',(x+1,y-3.15,0),sw,g,boost)
    cap(82+i*6,'10u 25V',(x-1,y+3.55,0),feed,g,fp='C_1206_3216Metric')
    cap(83+i*6,'100n',(x-.5,y+5.9,0),feed,g)
    for k in range(2):cap(84+i*6+k,'22u 10V',(x-8.5+k*3.5,y+5,0),rail,g,fp='C_0805_2012Metric')
add('D4','SS54','Device:D_Schottky','Diode_SMD:D_SMC',(65,38.3,0),['VIN_ISO',M],'LOGIC')
for r,pos in dict(U9=(12,44.7,0),C33=(18.2,46,90),C34=(14,43,90)).items():take(r,'LDO',pos)
for i,pos in enumerate([(55,5,-90),(60.1,5,-90),(65.2,5,-90),(70.3,5,-90),(29.1,10.8,0),(39,10.8,0)]):take('C'+str(50+i),'BANK',pos)
for i in range(60,67):take('C'+str(i),'BANK')
for i,(x,y,n) in enumerate([(20,46,V),(25.1,46,V),(30.2,46,V),(21,17,H),(21,26,H)]):take('C'+str(i+67),'BULK',(x,y,90),[n,G])
flags([G,M,H,V,S,'VIN_ISO'])
for k in list(parts):
    if k.startswith('#'):parts[k]['group']='MOUNT'
marks=[(24,51,'ALICE 02',.82,False,0)]
def supply(track,via):
    # Wide source path, power switch node, sense resistor and distribution.
    track(M,2.55,0,(47,5),(47,9.2),(52,9.2),(54.56,9))
    track(M,3.5,0,(54.56,9),(54.56,11.86))
    track(M,1.65,0,(54.56,11.86),(51.1,11.86),(50.38,11.14))
    track('SW11',2.22,0,(53.65,15.36),(53.65,18.9),(55.1,18.9))
    track('SW11',1.05,0,(52.65,15.32),(55.2,15.32),(55.2,18.45))
    track('SW11',3.1,0,(54.56,19.05),(59.78,19.05))
    track('LSENSE',3.2,0,(66.42,16.6),(66.42,20.87),(62.24,25.05))
    track(S,2.5,0,(68.16,25.1),(70.6,25.1))
    for x in (69.45,70.32):
        for y in (24.23,25.1,25.97):via(S,x,y)
    track(S,2.5,1,(68.16,25.1),(70.45,25.1))
    track(S,2.85,1,(73.65,6),(73.65,50.3),(77.9,54.55))
    for y in [6,21]:track(S,1.8,1,(73.65 if y!=45 else 70,y),(77,y))
    track(S,2.1,1,(73.65,24.9),(68.5,24.9),(68.5,36.75),(59.1,36.75),(59.1,26.7))
    track(S,2.6,1,(73.65,43),(62.1,54.55),(16,54.55))
    for x,y,tag in [(37,17.3,'SW6'),(53,40,'SW5')]:
        track(tag,.57,0,(x-1.125,y),(x-3.4,y),(x-3.4,19 if y<20 else y))
parts['U12']['lid']='ALICE_B:MAX98357A'
def move(m):
    for r,p in m.items():parts[r]['at']=(*p,parts[r]['at'][2])[:3]
for i in range(1,6):
    n=4 if i==1 else 3
    parts['J'+str(i)]['fp']=f'Connector_Molex:Molex_Micro-Fit_3.0_43650-0{n}15_1x0{n}_P3.00mm_Vertical'
move({'J1':(47,5,180),'J2':(77,45,-90),'J3':(15,54,-90),'J4':(77,6,-90),'J5':(77,21,-90),
    'J6':(63,5),'J9':(26.8,5.2),'J11':(7.3,59,0),'C76':(10,53),'U4':(30.5,11.5),'C8':(24,10),'C74':(25,15,90),
    'R14':(37,10),'C42':(50.38,12.1,90),'J17':(60,60),'R17':(34,43),'R18':(36,43),
    'R21':(27.4,36),'R22':(29.5,36),'R33':(28,31.5),'R34':(30.1,31.5),'R35':(28,26),'R36':(30.1,26),
    'C15':(41,36),'C16':(41,42),'C88':(53.5,43.6),'C82':(33.5,20.55),'C84':(32,28.3,90),'C85':(34,28.3,90),
    'L3':(29,18.9),'U11':(36,16),'C81':(37,12.9),'C83':(33.5,23),'R40':(40.6,17.8),'R41':(40.6,15.8)})

move({'J3':(16,54),'J11':(7,59.5),'C76':(9,52.1),'L3':(30.85,19),'C74':(22,13.5,0),'C82':(36,21.9,90),'C83':(33.6,24.4,0),'C88':(52,43.75),'J10':(80,36,0),'C42':(50.38,12.1,-90),'U11':(37,17.3),'C81':(37,14.2),'R40':(41,18.2),'R41':(41,16.25)})
move({'C67':(21.35,46),'C68':(26.45,46),'C69':(31.55,46),'R17':(35.6,43),'R18':(37.6,43),'C82':(33.2,24.45,0),'C83':(36.1,26.8,90),'C88':(52.5,43.9,90),'C89':(55.9,45,0)})
def branches(track,via):
    track(M,2.15,1,(47,5),(47,1.85),(70.3,1.85))
    track(V,1.35,1,(21.35,49.12),(31.55,49.12))
    track(H,1.25,1,(21,20.12),(21,22.88))
    track(M,1.1,1,(47,5),(47,13.8),(35.88,13.8),(35.88,10.8))
    track(M,1.1,1,(35.88,13.8),(26,13.8),(26,10.8))
old_supply=supply
def supply(track,via):
    old_supply(track,via)
    branches(track,via)
move({'C71':(21,26,-90),'C88':(52.7,45,90),'C83':(36.2,27.9,90)})
# Keep complete mating envelopes clear of both 4.4 mm shoulder sleeves.
move({'J2':(77.9,54.55),'J3':(16,54.55),'C33':(18.2,44.7,90),'J16':(69.6,60)})
parts['R14']['value']='120R R_TERM2'
