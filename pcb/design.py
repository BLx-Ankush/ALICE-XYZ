"""Single source for Board 1 component selection, connectivity and placement.
Coordinates are in mm, measured from the rear left mounting axis.
Positive X points forward, positive Y toward robot right. Angles are KiCad degrees.
"""
G='GND'
M='+12V_MOTOR'
S='+11V6_SERVO_LEG'
V='+5V_PELVIS'
A='+3V3_MCU'
T='+12V_TRUNK'
parts={}
def part(r,val,lid,fp,xy,nets,group):
    parts[r]=dict(value=val,lid=lid,fp=fp,at=xy,nets={str(i+1):n for i,n in enumerate(nets)},group=group)
part('F1', '20A DC', 'Device:Fuse', 'Fuse:Fuse_2920_7451Metric', (25.7, 5.6, 0), ['PACK', 'FUSED'], 'POWER')
part('Q1', 'Q_REV IPD90P03P4L-04', 'Transistor_FET:Q_PMOS_GDS', 'Package_TO_SOT_SMD:TO-252-3_TabPin2', (35.7, 4.2, 180), ['REV_GATE', 'FUSED', 'SAFE'], 'POWER')
part('D1', '12V', 'Device:D_Zener', 'Diode_SMD:D_SOD-323', (43, 9.5, -90), ['SAFE', 'REV_GATE'], 'POWER')
part('R1', '100k', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (43, 13.6, -90), ['REV_GATE', 'GND'], 'POWER')
part('R2', '2m 1% Kelvin', 'Device:R', 'Resistor_SMD:R_2512_6332Metric', (47, 4.1, 0), ['SAFE', '+12V_MOTOR'], 'POWER')
part('D2', 'D_TVS_REGEN SMCJ15A', 'Device:D_Zener', 'Diode_SMD:D_SMC', (57, 13.1, 0), ['+12V_MOTOR', 'GND'], 'POWER')
part('U1', 'INA226', 'Sensor_Energy:INA226', 'Package_SO:TSSOP-10_3x3mm_P0.5mm', (48.6, 12, 90), ['GND', 'GND', 'IBAT_ALERT_N', 'SDA', 'SCL', '+3V3_MCU', 'GND', '+12V_MOTOR', '+12V_MOTOR', 'SAFE'], 'SENSE')
part('C4', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (48.6, 7.72, 0), ['+3V3_MCU', 'GND'], 'SENSE')
part('R3', '100k', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (38.9, 10.4, 0), ['+12V_MOTOR', 'VBAT_ADC'], 'SENSE')
part('R4', '18k', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (38.9, 12.4, 0), ['VBAT_ADC', 'GND'], 'SENSE')
part('C5', '10n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (38.9, 14.5, 0), ['VBAT_ADC', 'GND'], 'SENSE')
part('R5', '10k', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (42.8, 23.6, 0), ['+3V3_MCU', 'IBAT_ALERT_N'], 'SENSE')
part('Q2', 'IRLR7843', 'Transistor_FET:Q_NMOS_GDS', 'Package_TO_SOT_SMD:TO-252-3_TabPin2', (26, 12.9, 180), ['GATE', 'DUMP_LOW', 'GND'], 'BRAKE')
part('U2', 'LMV331', 'Comparator:LMV331', 'Package_TO_SOT_SMD:SOT-23-5', (29, 25, 0), ['TRIP', 'GND', 'VREF', 'DUMP_EN', '+5V_PELVIS'], 'BRAKE')
part('U3', 'LM4040A25', 'Reference_Voltage:LM4040DBZ-2.5', 'Package_TO_SOT_SMD:SOT-23', (23.8, 24.5, 0), ['VREF', 'GND', None], 'BRAKE')
part('R6', '3k3', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (20.4, 28.5, 90), ['+5V_PELVIS', 'VREF'], 'BRAKE')
part('R7', '51k 0.1%', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (35.4, 27, 90), ['+12V_MOTOR', 'TRIP'], 'BRAKE')
part('R8', '10k 0.1%', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (27.5, 28, 0), ['TRIP', 'GND'], 'BRAKE')
part('R9', '1M', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (31.1, 28, 0), ['DUMP_EN', 'TRIP'], 'BRAKE')
part('R10', '1k5', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (33.2, 24, 90), ['+5V_PELVIS', 'DUMP_EN'], 'BRAKE')
part('R11', '22R', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (33.6, 10.4, 90), ['DUMP_EN', 'GATE'], 'BRAKE')
part('C6', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (29, 30, 0), ['+5V_PELVIS', 'GND'], 'BRAKE')
part('C7', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (23.4, 27.3, 0), ['VREF', 'GND'], 'BRAKE')
part('R13', '1m', 'Device:R', 'Resistor_SMD:R_2512_6332Metric', (11.5, 24.35, 180), ['+12V_MOTOR', '+12V_TRUNK'], 'POWER')
part('U4', 'SN65HVD230', 'Interface_CAN_LIN:SN65HVD230', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', (11.1, 29.25, 180), ['CAN_TX', 'GND', '+3V3_MCU', 'CAN_RX', None, 'CAN_L', 'CAN_H', 'GND'], 'CAN')
part('R14', '120R R_TERM1', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (5, 39, 90), ['CAN_H', 'CAN_L'], 'CAN')
part('C8', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (17, 27, 90), ['+3V3_MCU', 'GND'], 'CAN')
part('C9', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (4.2, 19, 0), ['+12V_TRUNK', 'GND'], 'CAN')
part('C10', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (68.5, 16.6, 90), ['+11V6_SERVO_LEG', 'GND'], 'SERVO')
part('C11', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (68.2, 38.8, 90), ['+11V6_SERVO_LEG', 'GND'], 'SERVO')
part('C12', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (68.2, 27.4, 90), ['+11V6_SERVO_LEG', 'GND'], 'SERVO')
part('C13', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (76, 3.6, -90), ['+12V_MOTOR', 'GND'], 'WHEEL')
part('C14', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (77.1, 56.7, 90), ['+12V_MOTOR', 'GND'], 'WHEEL')
part('U5', '74AHCT1G126', '74xGxx:74AHCT1G126', 'Package_TO_SOT_SMD:SOT-23-5', (58.5, 24, 0), ['STS_TXEN', 'STS_TX', 'GND', 'STS_DATA', '+5V_PELVIS'], 'SERVO')
part('U6', '74LVC1G125', '74xGxx:74LVC1G125', 'Package_TO_SOT_SMD:SOT-23-5', (58.5, 31, 0), ['STS_TXEN', 'STS_DATA', 'GND', 'STS_RX', '+3V3_MCU'], 'SERVO')
part('C15', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (63, 24, 90), ['+5V_PELVIS', 'GND'], 'SERVO')
part('C16', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (63, 30, 90), ['+3V3_MCU', 'GND'], 'SERVO')
part('R15', '4k7', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (65.6, 26, 90), ['+5V_PELVIS', 'STS_DATA'], 'SERVO')
part('R16', '47k', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (54, 24, 90), ['STS_TXEN', 'GND'], 'SERVO')
part('D3', 'PESD5V0S1BA', 'Device:D_TVS', 'Diode_SMD:D_SOD-323', (68.2, 31.5, 90), ['STS_DATA', 'GND'], 'SERVO')
part('D4', 'SS34', 'Device:D_Schottky', 'Diode_SMD:D_SMA', (16.7, 33.75, 180), ['VIN_ISO', '+12V_MOTOR'], 'BUCK')
part('U7', 'AP63205WU', 'Regulator_Switching:AP63205WU', 'Package_TO_SOT_SMD:TSOT-23-6', (21.2, 37.45, 0), ['+5V_PELVIS', 'VIN_ISO', 'VIN_ISO', 'GND', 'SW', 'BST'], 'BUCK')
part('L1', '4u7 Isat 4A', 'Device:L', 'Inductor_SMD:L_6.3x6.3_H3', (29, 38, 0), ['SW', '+5V_PELVIS'], 'BUCK')
part('C17', '10u 35V', 'Device:C', 'Capacitor_SMD:C_1206_3216Metric', (21.5, 40.4, 0), ['VIN_ISO', 'GND'], 'BUCK')
part('C18', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (17.2, 39, 90), ['VIN_ISO', 'GND'], 'BUCK')
part('C19', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (23.65, 34.65, 0), ['BST', 'SW'], 'BUCK')
part('C20', '22u 10V', 'Device:C', 'Capacitor_SMD:C_0805_2012Metric', (34.0, 38, 90), ['+5V_PELVIS', 'GND'], 'BUCK')
part('C21', '22u 10V', 'Device:C', 'Capacitor_SMD:C_0805_2012Metric', (36.5, 38, 90), ['+5V_PELVIS', 'GND'], 'BUCK')
part('J10', 'ICM-42688-P SPI', 'Connector_Generic:Conn_02x04_Odd_Even', 'Connector_PinHeader_1.27mm:PinHeader_2x04_P1.27mm_Vertical', (41.9, 28.1, 0), ['+3V3_MCU', 'GND', 'SCK', 'MOSI', 'MISO', 'CS', 'INT1', 'GND'], 'SENSE')
part('C22', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (42.6, 34.6, 0), ['+3V3_MCU', 'GND'], 'SENSE')
part('C23', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (14.0, 50, 0), ['+3V3_MCU', 'GND'], 'RANGE')
part('C24', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (27.1, 50, 0), ['+3V3_MCU', 'GND'], 'RANGE')
part('C25', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (40.2, 50, 0), ['+3V3_MCU', 'GND'], 'RANGE')
part('C26', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (53.3, 50, 0), ['+3V3_MCU', 'GND'], 'RANGE')
part('R17', '2k2', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (31, 48, 0), ['+3V3_MCU', 'SDA'], 'RANGE')
part('R18', '2k2', 'Device:R', 'Resistor_SMD:R_0603_1608Metric', (35, 48, 0), ['+3V3_MCU', 'SCL'], 'RANGE')
part('C27', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (63.65, 15.1, 0), ['+3V3_MCU', 'GND'], 'SPINE')
part('C28', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (19.5, 23.7, 0), ['+5V_PELVIS', 'GND'], 'SPINE')
part('C29', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (60, 40.4, 0), ['+3V3_MCU', 'GND'], 'SPINE')
part('C30', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (5, 17, 0), ['PACK', 'GND'], 'POWER')
part('C31', '100n', 'Device:C', 'Capacitor_SMD:C_0603_1608Metric', (9.3, 13.4, 90), ['+12V_MOTOR', 'GND'], 'BRAKE')
part('H1', 'M3', 'Mechanical:MountingHole', 'MountingHole:MountingHole_3.2mm_M3', (0, 0, 0), [], 'SPINE')
part('H2', 'M3', 'Mechanical:MountingHole', 'MountingHole:MountingHole_3.2mm_M3', (85, 0, 0), [], 'SPINE')
part('H3', 'M3', 'Mechanical:MountingHole', 'MountingHole:MountingHole_3.2mm_M3', (85, 60, 0), [], 'SPINE')
part('H4', 'M3', 'Mechanical:MountingHole', 'MountingHole:MountingHole_3.2mm_M3', (0, 60, 0), [], 'SPINE')
part('#FLG000', 'PWR_FLAG', 'power:PWR_FLAG', '', (0, 0, 0), ['GND'], 'SPINE')
part('#FLG001', 'PWR_FLAG', 'power:PWR_FLAG', '', (0, 0, 0), ['+12V_MOTOR'], 'SPINE')
part('#FLG003', 'PWR_FLAG', 'power:PWR_FLAG', '', (0, 0, 0), ['VIN_ISO'], 'SPINE')
def header(i,label,fp,at,nets,g):
    part('J'+str(i),label,'Connector_Generic:Conn_01x%02d'%len(nets),fp,at,nets,g)
def R(i,v,xy,u,w,g='SPINE',large=False):
    part('R'+str(i),v,'Device:R','Resistor_SMD:'+('R_2512_6332Metric' if large else 'R_0603_1608Metric'),xy,[u,w],g)
def C(i,v,xy,u,w=G,g='SPINE',fp='C_0603_1608Metric'):
    part('C'+str(i),v,'Device:C','Capacitor_SMD:'+fp,xy,[u,w],g)
def sh(n):return f'Connector_JST:JST_SH_SM0{n}B-SRSS-TB_1x0{n}-1MP_P1.00mm_Horizontal'
def nano(n):return f'Connector_Molex:Molex_Nano-Fit_105313-xx0{n}_1x0{n}_P2.50mm_Horizontal'
wire='Connector_Wire:SolderWire-1.5sqmm_1x02_P6mm_D1.7mm_OD3mm'
header(1,'J_BAT 16AWG',wire,(10,4.72,0),[G,'PACK'],'POWER')
header(2,'J_CHG',sh(2),(14,12,90),['PACK',G],'POWER')
header(3,'J_DUMP 2R pulse',wire,(13,17,0),[M,'DUMP_LOW'],'BRAKE')
header(4,'J_TORSO_TRUNK',nano(4),(58.4,39,-90),[T,G,'CAN_H','CAN_L'],'CAN')
for i,y in enumerate([16.5,38.5]):
    tag='LR'[i]
    header(5+i,'J_STS_LEG_'+tag,nano(3),(74.2,y,0),[S,G,'STS_DATA'],'SERVO')
    header(8+i,'J_HUB_'+tag,nano(2),(74.2,[6.4,51.1][i],0),[M,G],'WHEEL')
    header(17+i,'J_HUB_'+tag+'_IO',sh(5),(56.1+i*10.1,6.5,180),['WHEEL_'+tag+'_'+k for k in ['PWM','DIR','BRAKE','ENC_A','ENC_B']],'WHEEL')
header(7,'J_STS_KICK',nano(3),(69.7,39,-90),[S,G,'STS_DATA'],'SERVO')
for i,t in enumerate(['FL','FR','RL','RR']):
    header(11+i,'J_TOF_'+t,sh(5),(11.6+i*9.6,53,0),[A,G,'SDA','SCL','XSHUT_'+t],'RANGE')
header(15,'J_SERVICE', 'Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal',(81,30,90),['+5V_USB_SENSE','USB_DM','USB_DP',G,'U0TXD','U0RXD'],'SERVICE')
part('U8','ESP32-S3-WROOM-1-N8','RF_Module:ESP32-S3-WROOM-1','RF_Module:ESP32-S3-WROOM-1',(13.05,30,90),
    [G,A,'EN','CAN_TX','CAN_RX','WHEEL_L_PWM','WHEEL_L_DIR','WHEEL_L_BRAKE','STS_TXEN','STS_TX','STS_RX','SDA','USB_DM_SOC','USB_DP_SOC','VBAT_ADC','IBAT_ALERT_N','SCL','CS','MOSI','SCK','MISO','INT1','XSHUT_FL','XSHUT_FR','XSHUT_RL','XSHUT_RR','BOOT0','USB_PRESENT',None,None,'WHEEL_L_ENC_A','WHEEL_L_ENC_B','WHEEL_R_PWM','WHEEL_R_DIR','WHEEL_R_BRAKE','U0RXD','U0TXD','WHEEL_R_ENC_B','WHEEL_R_ENC_A',G,G],'SPINE')
part('U9','AP7361C-33E','Regulator_Linear:AP7361C-33E','Package_TO_SOT_SMD:SOT-223-3_TabPin2',(12,44.7,0),[V,G,A],'SPINE')
for i,n in enumerate(['BOOT0','EN']):
    part('SW'+str(i+1),'BOOT' if not i else 'RESET','Switch:SW_Push','Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2',(23+6.1*i,43,0),[n,G],'SERVICE')
    R(19+i,'10k',(22+4*i,46.25,0),A,n)
C(32,'1u',(30.1,46.3,0),'EN')
C(33,'10u',(17.35,45.5,90),A,G,'SPINE','C_0805_2012Metric')
C(34,'10u',(7.3,44.6,90),V,G,'SPINE','C_0805_2012Metric')
C(35,'10u',(11,18,0),A,G,'SPINE','C_0805_2012Metric')
for i,n in enumerate(['USB_DM','USB_DP']):
    R(21+i,'22R',(28+i*2.1,37,90),n+'_SOC',n,'SERVICE')
    part('D'+str(5+i),'PESD5V0U1BA','Device:D_TVS','Diode_SMD:D_SOD-323',(76,27.9+i*2,0),[n,G],'SERVICE')
part('D7','BAT54H','Device:D_Schottky','Diode_SMD:D_SOD-123',(75.5,33.4,0),['USB_SENSE_D','+5V_USB_SENSE'],'SERVICE')
R(23,'22k',(72.3,34.1,90),'USB_SENSE_D','USB_DET','SERVICE')
R(24,'100k',(70.4,33.9,90),'USB_DET',G,'SERVICE')
part('Q5','2N7002','Transistor_FET:Q_NMOS_GSD','Package_TO_SOT_SMD:SOT-23',(67.2,33,0),['USB_DET',G,'USB_PRESENT'],'SERVICE')
R(25,'10k',(66.9,36.1,0),A,'USB_PRESENT','SERVICE')
# LTC3891FE. GNDS 4,5,18 and exposed pad 21. Ground ILIM for 30 mV.
part('U10','LTC3891FE','ALICE_B:LTC3891FE','Package_SO:TSSOP-20-1EP_4.4x6.5mm_P0.65mm_EP2.15x3.35mm',(46.1,23.4,0),
     ['SOFT',G,'DRV5',G,G,'RUN',S,'LSENSE','FB11','ITH',None,'TG','SW11','BOOST11','BG','DRV5',G,G,M,G,G],'DRIVE')
for i,t in enumerate([[ 'SW11']*3+['TG',M],[G]*3+['BG','SW11']]):
    part('Q'+str(i+3),'SiRA80DP','Transistor_FET:Q_NMOS_SSSGD_AvalancheRated','Package_SO:PowerPAK_SO-8_Single',(56.9,13.1+i*6.1,90),t,'DRIVE')
part('L2','XAL1060-152ME','Device:L','Inductor_SMD:L_Coilcraft_XAL1060-XXX',(65.9,17.1,0),['SW11','LSENSE'],'DRIVE')
R(26,'1m5 1W',(66.5,25.6,180),'LSENSE',S,'DRIVE',True)
R(27,'135k 0.1%',(38.9,25,0),S,'FB11','LOOP')
R(28,'10k 0.1%',(38.9,27,0),'FB11',G,'LOOP')
R(29,'22k',(43.1,28.3,0),'ITH','COMP','LOOP')
C(36,'3n3',(43.1,30.2,0),'COMP',G,'LOOP')
C(37,'100p',(46.4,28.4,0),'ITH',G,'LOOP')
C(38,'100n',(40,20.5,0),'SOFT',G,'LOOP')
R(30,'100k',(37,21.5,90),M,'RUN','LOOP')
R(31,'20k',(40.2,22.6,0),'RUN',G,'LOOP')
C(39,'4u7',(51.7,21.6,90),'DRV5',G,'DRIVE','C_0805_2012Metric')
C(40,'100n',(52,25.8,90),'BOOST11','SW11','DRIVE')
part('D8','PMEG4010','Device:D_Schottky','Diode_SMD:D_SOD-123',(55,24.8,90),['BOOST11','DRV5'],'DRIVE')
C(41,'1u 25V',(46,18.5,0),M,G,'DRIVE')
C(42,'10u 25V',(58.7,8.6,0),M,G,'DRIVE','C_1206_3216Metric')
C(43,'10u 25V',(54.4,8.6,0),M,G,'DRIVE','C_1206_3216Metric')
for i,(rail,val,xy) in enumerate([(M,'100u 25V',(24+i*5.1,5.1,90)) for i in range(10)]+[(S,'100u 25V',(66.9,14.5+i*5,180)) for i in range(7)]+[(V,'100u 25V',(27.8+5.05*i,41,90)) for i in range(5)]):
    r='C'+str(i+50)
    part(r,val,'Device:C_Polarized','Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D',xy,[rail,G],'BANK' if i<12 else 'BULK')
    parts[r]['back']=True
for ref,pos in {'Q2':(25.9,13.1,180),'D2':(37,13.25,0),'U1':(46.1,12.25,90),'C4':(49,12.2,90),'D1':(42.3,9.6,-90),'R1':(42.3,13.5,-90),'R3':(34,18,0),'R4':(38,18,0),'C5':(42,18,0),'R5':(26.8,18,0),
'U2':(31.4,23.3,0),'U3':(31.1,28.1,0),'R6':(28,27.7,90),'R7':(31.7,20.4,0),'R8':(35,22,90),'R9':(35,26,90),'R10':(28,23,90),'R11':(32.8,16.2,0),'C6':(31,30.9,0),'C7':(35,30.3,90),
'R13':(53.3,35.4,0),'U4':(49,45.5,0),'R14':(47.3,50,0),'C8':(44.2,44.8,90),'C9':(57.7,37,0),'C10':(71.1,16.4,90),'C11':(72,43,90),'C12':(68.4,36.7,0),'C13':(71.8,6.6,90),'C14':(71.7,52,90),
'U5':(60,30.2,0),'U6':(60,34.9,0),'C15':(63.4,30.3,90),'C16':(63.4,34.6,90),'R15':(57,30,90),'R16':(57,33.6,90),'D3':(67,29.5,0),
'D4':(31.3,34,0),'U7':(35.5,39,0),'L1':(39.4,45.2,0),'C17':(36.1,34.4,90),'C18':(32.1,39,90),'C19':(38.1,36.4,0),'C20':(34,45.3,90),'C21':(34,49,0),'J10':(42.1,34.5,0),'C22':(42.7,39.8,0),
'C23':(12,49,0),'C24':(21,49,0),'C25':(29,49,0),'C26':(41,49,0),'R17':(25,49,0),'R18':(37,49,0),'C27':(8.8,18,90),'C28':(17.6,42.3,0),'C29':(10,19,0),'C30':(16.7,9,0),'C31':(18.7,13,0)}.items():parts[ref]['at']=pos
parts.pop('C29')
parts['R5']['value']='10k DNP'
for i,n in enumerate([S,V,'+5V_USB_SENSE']):
    part('#FLG01'+str(i),'PWR_FLAG','power:PWR_FLAG','',(0,0,0),[n],'FLAGS')
def place(pos,back=False):
    for r,pt in pos.items():
        parts[r]['at']=(*pt,parts[r]['at'][2])[:3]
        if back:parts[r]['back']=True
place({'J3':(12.2,17.2),'D2':(37.45,13.2),'D1':(43.5,7.65),'R1':(43.35,12.7),'U1':(47,12.3),'C4':(50,12.1),'R11':(31.5,17.7),'R3':(35,18.2),'R4':(38.6,18.2),'C5':(42.2,18.2),'C41':(46.5,18.3),
       'Q3':(56.8,13.55),'Q4':(56.8,20.95),'U10':(46.75,23.5),'R13':(52,35.05),'J15':(81,30),'D7':(74.5,34.45),
       'C10':(70.7,13,0),'C11':(74.55,47.2,0),'C12':(63,36.15),'C9':(56.35,36.9,90),
       'C27':(8.15,18.3),'C30':(18.7,9.4,90),'C31':(18.7,13,90),'C42':(52.55,11.6,90),'C43':(52.5,15.55,90),'C13':(71.5,6.4),'D8':(55.9,26.15,0),
       'C22':(42.6,40.6),'C19':(39.8,36.35,90),'D4':(31.15,33.6),'R21':(27.9,37.85),'R22':(30,37.85),'C17':(36.8,34.4,90),'C33':(18.2,46,90),'C28':(19,42.2),'C34':(20.4,46,90),'R19':(23,46.45),'C23':(13.9,49.1),'C24':(19,48.8),'C25':(30,48.8),'C26':(44.4,46,90),'C21':(32.05,45.8,90),'C20':(34.4,45.7,90),'C32':(38.8,39.1,90),'R17':(23,48.75),'R18':(26.5,48.75)})
place({'U4':(48,28),'C8':(43.3,27.2),'R14':(49.6,32.2,0),'C35':(10,41,0),'C23':(11,48),'C24':(15,48),'R17':(15,51),'C34':(15,43,90)},True)
place({'C'+str(i+50):(22.7+i*5.1,5,-90) for i in range(10)})
place({'C'+str(i+60):(65.4,12.4+i*5.1,180) for i in range(5)})
place({'C65':(55.7,26.7,180),'C66':(55.7,31.8,180)})
place({'C'+str(i+67):(23.5+5.05*i,46.5,90) for i in range(5)})
place({'C10':(70.8,11,0),'C12':(58.8,26.5,90),'C42':(52.5,12.4,90),'C43':(52.4,17.25,90),'SW1':(22.8,42.5),'SW2':(28.7,42.5),'C28':(18.25,42.1),'C21':(31.95,47,90),'C32':(31.55,30.6),'R23':(71,34,90),'R24':(69.25,34,90),'U4':(47,28),'C8':(42.25,27.5),'C65':(56.1,26.7),'C66':(56.1,31.8)})
place({'C9':(58.1,35.9,0),'C32':(28.4,36.7,90)},True)
place({'C10':(75.7,12.75,0),'C12':(60.05,26.5,90),'C25':(28.7,48.6),'Q5':(66.2,33),'R24':(69.4,34,90)})
place({'R18':(18.4,51,0)},True)
for i,tag in enumerate('LR'):
    parts['J'+str(i+8)]=parts.pop('J'+str(i+17))
    header(5+i,'J_STS_LEG_'+tag+' + HUB PWR',nano(5),(73.25,[3.2,46.8][i],0),[M,G,'STS_DATA',G,S] if not i else [S,G,'STS_DATA',G,M],'SERVO')
place({'C10':(74,16.6),'C11':(74,43.5),'C13':(74,1.1,0),'C14':(74,58.9,0)})
place({'J5':(70.42,3.1),'J6':(70.42,46.9),'J7':(66.35,39),'J4':(56.35,39),'J8':(54.25,5.5),'J9':(63.55,5.5),'C13':(71.5,17.2),'C14':(71,43.5),'C11':(74.8,43.5),
'L2':(63.1,16.6),'Q3':(54.56,12.55),'Q4':(54.56,19.95),'C42':(50.45,10.95),'C43':(50.45,15.9),'C4':(47.5,8.1,0),'C39':(51,23.8),'C40':(52,27.65,0),'C9':(56.35,36),
'R26':(63.55,25.1),'C12':(58.5,25.9,90),'D8':(55.65,25),'R16':(56.8,33.6)})
place({'C10':(75.5,16.6),'C13':(71.5,17.5),'C12':(58.95,25.9,90),'C39':(51.75,25.12,0),'R2':(45.8,4.1),'J8':(54.65,5.12),'J9':(63.75,5.12),'C42':(50.38,11.03),'C59':(34.6,14.6,0)})
place({'R2':(46.1,4.1),'U10':(46.3,23.5),'C39':(51.45,23.45,90),'D8':(55.6,25.8)})
place({'C39':(48.1,20,0),'C43':(56.4,15,0)},True)
place({'C60':(64,12.4),'C40':(51.4,27.9),'C56':(33.7,20,0),'C57':(24.3,14.8,0)})
place({'R26':(65.2,25.1,0)})

# Trunk-only variant. Horizontal M3 axis perpendicular to the rear board edge.
stud='Mounting_Wuerth:Mounting_Wuerth_WP-SMRA-M3_L7mm_7466303_Horizontal'
for i,x,net in [(4,55.5,T),(16,48.5,G)]:
    header(i,'7466303 '+net,stud,(x,42,-90),[net],'CAN')
header(17,'CAN trunk','Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal',(52,52.3,0),['CAN_H','CAN_L'],'CAN')

