"""Section colors for each tested pose, from actual generated pose STLs."""
from render_precision_atlas import *
def leg(m,s,key,scale,offset):
    p=scene(m)
    def keep(n):
        return n.startswith(tuple(prefix+s for prefix in ('thigh_','hip_pitch_','knee_pitch_','drive_hip_pitch_','drive_knee_pitch_','shank_','wheel_','drive_wheel_')))
    hip=np.array(p['pelvis']['transform'])@[0,0,195,1]
    knee=np.array(p['thigh_'+s]['transform'])@[-91.241437954,0,125,1]
    hub=np.array(p['shank_'+s]['transform'])@[0,0,55,1]
    point=(hip[:3]+hub[:3])*.5
    point[0]=.5*(min(knee[0]-60,hub[0])+max(hip[0],hub[0]+55))
    point[1]=110 if s=='L' else -110
    if m==4 and s=='L':point[2]=203
    if m==4 and s=='R':point[0]=-78
    return viewplate(3,m,point,offset,scale,keep,(1380,1090),key)
def plate():
    d=json.loads((DIR/'service_final.json').read_text())
    stats={r['pose']:r for r in d['records']}
    page=Image.new('RGB',(2868,2710),'#132d44')
    pen=ImageDraw.Draw(page)
    paint(pen,(38,22),'ALICE     /     REAR KNEE SERVICE LOOP',64,'#ffffff',True)
    paint(pen,(40,110),'5 mm lead   •   6 mm protected diameter   •   350 mm cut length   •   15 mm minimum bend requirement',36,'#a6e5ed')
    for i,(m,s,title,span,offset) in enumerate([
        (0,'L','Standing   /   left',138,(120,-800,95)),(5,'L','Carry fold   /   left',125,(100,-800,108)),
        (4,'L','Stair   /   climbing leg',116,(112,-800,115)),(4,'R','Stair   /   support leg',151,(112,800,120))]):
        im=leg(m,s,'_loop'+str(i),span,offset)
        x=36+i%2*1416
        y=193+i//2*1242
        page.paste(im,(x,y))
        row=stats[MODES[m]]
        paint(pen,(x+6,y+1097),title,44,'white',True)
        paint(pen,(x+6,y+1160),'Bend radius %.2f mm     /     Peak interference %.3f mm³'%(row['bend_mm'][s],row['peak_overlap_mm3']),33,'#a6e5ed')
    page.save(DIR/'knee_loop_inspection.png')
    page.thumbnail((1060,990))
    page.save(TMP/'loop_preview.png')
if __name__=='__main__':plate()
