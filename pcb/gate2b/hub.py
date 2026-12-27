from io_blocks import *
titletext='HEAD    /    SATELLITE HUB'
groups={'NECK':'Shared eight-wire flex and local protection','EYES':'SPI clock and data, independent selects','SENSORS':'Gaze IMU and crown touch breakout','ANT':'6 V serial antenna actuators','MOUNT':'Removable cradle and camera anchor','FLAGS':'Incoming supplies'}
P='+3V3_HEAD'
B6='+6V0_ANT'
j(1,'J_NECK_UMBILICAL',(8,14,90),[B6,G,'SPI_SCK','SPI_MOSI',P,'SDA','SCL','STS_DATA'],'NECK','GH')
for i,net in enumerate(['SPI_SCK','SPI_MOSI','SDA','SCL','STS_DATA',P,B6]):
    add('D'+str(i+1),'PESD5V0U1BA' if i<6 else 'PESD6V0S1BA','Device:D_TVS','Diode_SMD:D_SOD-323',(6+i*3,15,90),[net,G],'NECK',True)
cap(1,'10u 10V',(14,11,90),P,'NECK',fp='C_0805_2012Metric')
cap(2,'100n',(14,14.5,90),P,'NECK')
add('U1','PCA9538PW','Interface_Expansion:PCA9538PW','Package_SO:TSSOP-16_4.4x5mm_P0.65mm',(20,12,0),[G,G,P,'CS_L','CS_R','DC','OLED_RST',G,'TOUCH_N','IMU_INT',None,None,None,'SCL','SDA',P],'EYES')
cap(3,'100n',(25.6,10.6,90),P,'EYES')
for i,side in enumerate('LR'):
    j(2+i,'J_OLED_'+side,(30.3,6.5+15*i,0),[P,G,'SPI_SCK','SPI_MOSI','DC','CS_'+side,'OLED_RST'],'EYES')
    res(1+i,'10k',(26.7+i*3.4,15,0),[P,'CS_'+side],'EYES')
    cap(4+i,'1u',(35,12.7+3*i,0),P,'EYES')
    j(6+i,'J_ANT_'+side,(10.7,3.45+21.1*i,0),[B6,G,'STS_DATA'],'ANT')
add('C6','100u 16V polymer','Device:C_Polarized','Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D',(11.5,7,0),[B6,G],'ANT',True)
cap(7,'100n',(14,18,90),B6,'ANT')
j(4,'J_HEAD_IMU',(20.1,3.5,0),[P,G,'SDA','SCL','IMU_INT'],'SENSORS')
j(5,'J_TOUCH_CROWN',(20.1,24.5,0),[P,G,'SDA','SCL','TOUCH_N'],'SENSORS')
res(3,'10k',(19,18,0),[P,'TOUCH_N'],'SENSORS')
res(4,'47k',(23,18,0),[G,'OLED_RST'],'EYES')
for i,(x,y) in enumerate([(3,3),(39,3),(39,25),(3,25),(38.9,9.7),(38.9,18.3)]):hole(i+1,x,y,True)
for i in [5,6]:parts['H'+str(i)]['value']='J_CAM_STEREO_PASS '+str(i-4)
flags([G,P,B6])
marks=[(28.5,24.8,'03',.85)]
def supply(track,via):
    track(B6,.8,0,(9.95,18.375),(9.95,20.15),(9.7,20.4),(9.7,25.825))
    track(B6,.8,0,(9.95,18.375),(12.4,18.375),(12.4,6.9),(9.7,6.9),(9.7,4.8))
