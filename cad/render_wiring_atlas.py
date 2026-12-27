"""Two inspection views per loom. The shell is hidden for connector access."""
from render_precision_atlas import *
def create():
    proof=json.loads((DIR/'service_final.json').read_text())
    stats={p['pose']:p for p in proof['records']}
    page=Image.new('RGB',(4472,2630),'#11293e')
    pen=ImageDraw.Draw(page)
    paint(pen,(44,18),'ALICE     /     HARNESS ROUTING',65,'white',True)
    paint(pen,(48,109),'Left side     •     Shells removed at board exits     •     Protected cable envelopes from the pose models',36,'#a6ddea')
    def hip(n):return n.startswith(('pelvis_pcb','drive_hip_pitch_L','hip_pitch_L','thigh_L','loom_hip_L')) and not n.endswith('_wire')
    def arm(n):return n.startswith(('torso_pcb','loom_arm_L','drive_shoulder','drive_elbow','shoulder','elbow','upper_arm','forearm','knuckle')) and not '_R' in n
    def knee(n):return n.startswith(('thigh_L','hip_pitch_L','knee_pitch_L','drive_hip_pitch_L','drive_knee_pitch_L','shank_L','wheel_L','drive_wheel_L')) and not n.endswith('_shield')
    for i,(title,m,pt,look,span,keep) in enumerate([
        ('Hip   /   standing',0,(-18,63,185),(220,465,-280),86,hip),
        ('Shoulder and elbow   /   standing',0,(-46,114,355),(160,570,285),133,arm),
        ('Knee   /   standing',0,(-57,106,122),(85,900,90),141,knee),
        ('Hip   /   carry fold',5,(-22,55,49),(220,465,-280),88,hip),
        ('Shoulder and elbow   /   handoff',3,(75,119,349),(275,560,400),143,arm),
        ('Knee   /   stair ascent',4,(-9,117,204),(96,750,105),123,knee)]):
        im=viewplate(3,m,pt,look,span,keep,(1452,1036),'bus'+str(i))
        x=22+1488*(i%3)
        y=189+1216*(i//3)
        page.paste(im,(x,y))
        c=['#62e5dc','#ff925f','#ffc47a'][i%3]
        paint(pen,(x+8,y+1047),title,43,'white',True)
        record=stats[MODES[m]]
        if i%3==2:lead,L,R=5.,350.,record['bend_mm']['L']
        else:
            row=record['limbs'][('loom_hip_L','loom_arm_L')[i%3]]
            lead,L,R=row['lead_mm'],row['centerline_mm'],min(row['radii_mm'])
        paint(pen,(x+10,y+1110),f'Ø{lead:.1f} mm lead     /     {L:.2f} mm route     /     R{R:.2f} mm minimum',34,c)
    page.save(OUT/'hip_shoulder_knee_wiring_atlas.png')
    page.thumbnail((1510,1030))
    page.save(TMP/'wiring_preview.png')
if __name__=='__main__':create()
