"""Check a 5 mm harness envelope against knee and shoulder hardware, in place.
Evaluate an offset feed at the limit of the existing concentric shank bore.
"""
from precision_motion import *
def check():
    p=load()
    rows={}
    for side,sy in [('L',1),('R',-1)]:
        knee='knee_pitch_'+side
        sh='shank_'+side
        pin=p[knee+'_linkage_pin']
        c=cyl(pin,1.3)[0]
        o=V(c.Center.x,sy*105.6,c.Center.z)
        direction=V(0,sy,0)
        boss=cyl(pin,5.)[0]
        wall=next(a for a in cyl(p[sh],5.4) if (a.Center-o).cross(direction).Length<.02)
        options=[]
        for i in range(9):
            dr=wall.Radius-2.5 if i else 0
            dv=dr*V(math.cos(i*math.pi/4),0,math.sin(i*math.pi/4))
            volume=Part.makeCylinder(2.5,6.,o+dv,direction)
            hits={}
            for k in [knee+'_linkage_pin',knee+'_output_horn',sh+'_collector',sh]:
                v=abs(volume.common(p[k]).Volume)
                if v>.0001:hits[k]=v
            options.append(dict(offset_mm=list(dv),overlap_mm3=hits))
        # The free annulus is only 0.4 mm across radially. A round 5 mm
        # feed needs at least 5 mm radial width to bypass the pin head.
        guide=cyl(p['thigh_'+side+'_wire'],1.15)[0]
        end=cyl(p[sh+'_wire'],1.15)
        rows[side]=dict(knee_center_mm=list(o),shaft_od_mm=2*cyl(pin,2.)[0].Radius,
            head_od_mm=2*boss.Radius,clear_bore_mm=2*wall.Radius,bore_id_mm=2*c.Radius,
            radial_bypass_capacity_mm=wall.Radius-boss.Radius,diameter_needed_mm=5.,
            axial_tests=options,wire_diameters_mm=[2*guide.Radius,2*end[0].Radius],
            external_loop_verified=False,existing_passage_clear=any(not t['overlap_mm3'] for t in options))
        print(side,rows[side]['radial_bypass_capacity_mm'],options[0],flush=True)
    write(DIR/'bypass.json',dict(assembly=sha(FULL),results=rows,scope='Concentric passage and offset limits within existing bore. No claim on a new external loop around the outside of the fork.'))
if __name__=='__main__':check()
