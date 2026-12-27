from precision_motion import *
def hardware(p):
    mount={}
    for board,posts,base,grid in [('pelvis_pcb_board1','pelvis_pcb1_standoffs','pelvis',[85,60]),
                                  ('torso_pcb_board2','torso_pcb2_standoffs','torso',[85,65])]:
        holes=cyl(p[board],1.65)
        pilots=cyl(p[posts],1.25)
        grid_points=np.array([list(c.Center)[:2] for c in holes])
        pitch=sorted(np.ptp(grid_points,axis=0),reverse=True)
        offsets=[min(np.linalg.norm(np.cross(np.array(b.Center)-np.array(a.Center),np.array(a.Axis))) for b in pilots) for a in holes]
        gaps=[[s.distToShape(p[base])[0],s.distToShape(p[board])[0]] for s in p[posts].Solids]
        mount[board]=dict(holes_mm=grid_points.tolist(),pitch_mm=pitch,offsets_mm=offsets,base_and_board_gaps_mm=gaps,
            passed=len(holes)==len(pilots)==len(gaps)==4 and max(offsets)<=.02 and np.max(gaps)<=.5 and np.max(abs(np.array(pitch)-grid))<=.02)
        print(board,mount[board],flush=True)
    battery=p['battery_4s1p_lifepo4']
    b=fitbox(battery)
    sizes=b[3:]-b[:3]
    contacts={}
    for k in ('pelvis','pelvis_battery_door'):
        contacts[k]=dict(gap_mm=battery.distToShape(p[k])[0],interference_mm3=abs(battery.common(p[k]).Volume))
    stops={}
    for label,x in [('fore',36),('aft',-64)]:
        stops[label]=[Part.makeLine(V(x,0,b[-1]-.1),V(x,0,b[-1]+1)).common(p['pelvis']).Length]
    mount['battery']=dict(sizes_mm=sizes.tolist(),contacts=contacts,top_stops_mm=stops,
        passed=max(abs(sizes-[142,74,38]))<.02 and all(c['gap_mm']<=.5 and c['interference_mm3']<=.001 for c in contacts.values()) and all(v[0]>.9 for v in stops.values()))
    print(mount['battery'],flush=True)
    routes={}
    def check(name,points,r=2.5):
        hits=[]
        for start,end in zip(points,points[1:]):
            d=V(*end)-V(*start)
            probe=Part.makeCylinder(r,d.Length,V(*start),d)
            for n,shape in p.items():
                if not probe.BoundBox.intersect(shape.BoundBox):continue
                val=abs(probe.common(shape).Volume)
                if val>1e-5:hits.append([start,end,n,val])
        print(name,hits,flush=True)
        routes[name]=dict(points_mm=points,probe_diameter_mm=r*2,obstructions_mm3=hits,clear=not hits)
    check('board1_spine_board2',[(-55,0,219),(-80,0,219),(-80,0,270.55),(-4,0,270.55),(-4,0,275.15)])
    check('board2_neck',[(0,0,280.15),(0,0,339.55)],3.75)
    check('head_entry',[(0,0,393.85),(0,0,406)],3.75)
    cable=p['stewart_umbilical']
    ends_umbilical=[(2*e.Curve.Radius,list(e.Curve.Center)) for e in cable.Edges if isinstance(e.Curve,Part.Circle)]
    for s,sign in [('L',1),('R',-1)]:
        check('board1_hip_'+s,[(0,29*sign,216.5),(0,54.9*sign,216.5)])
        check('board2_shoulder_'+s,[(4,30*sign,280.15),(4,30*sign,319.05),(4,99.5*sign,319.05),(4,99.5*sign,293),(4,111.5*sign,293)])
        # The lead runs around the rear cowling. It never enters a shaft.
        k='knee_pitch_'+s
        pin=p[k+'_linkage_pin']
        shaft=cyl(pin,2.)[0]
        arms=[p[k+'_'+s+'_wire'] for k in ('thigh','shank')]
        wires=[cyl(a,3.)[0] for a in arms]
        seats=[cyl(p[k+'_'+s+'_collector'],3.03)[0] for k in ('thigh','shank')]
        gap=arms[0].distToShape(arms[1])[0]
        routes['knee_to_hub_'+s]=dict(pin_bore_mm=0,pin_shaft_mm=shaft.Radius*2,
            boot_bores_mm=[v.Radius*2 for v in seats],protected_od_mm=[v.Radius*2 for v in wires],
            lead_mm=5.,sheath_wall_mm=.5,split_gap_mm=gap,
            clear=not cyl(pin,1.3) and gap<1e-7 and min(v.Radius for v in seats)>3.,
            reason='Full diameter sleeve routed externally from hip-side to hub-side termination. Solid M4 pin.')
        for kind,root,port,end,lead,r in [('hip','pelvis_pcb_board1','pelvis','thigh_'+s,5.5,3.),
                                          ('arm','torso_pcb_board2','torso','forearm_'+s,3.8,2.2)]:
            n='loom_'+kind+'_'+s
            wire=p[n]
            terminals=[f for f in wire.Faces if isinstance(f.Surface,Part.Plane) and abs(f.Area-math.pi*r*r)<1e-5]
            assert len(terminals)==2
            terminals.sort(key=lambda t:t.distToShape(p[root])[0])
            gaps=[f.distToShape(p[k])[0] for f,k in zip(terminals,[root,end])]
            # Forearm end extends inside the service volume. Test the through
            # slot against the actual jacket in addition to the endpoint.
            seat=wire.distToShape(p[end])[0]
            sleeve=wire.distToShape(p[port])[0]
            ends=[list(f.CenterOfMass) for f in terminals]
            angles=[f.Surface.MajorRadius for f in wire.Faces if isinstance(f.Surface,Part.Toroid)]
            guide_r=3.325 if kind=='hip' else 2.5
            guide=[f for f in p[port].Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-guide_r)<1.e-5 and f.CenterOfMass.y*sign>0 and abs(f.CenterOfMass.x-(38 if kind=='hip' else 39))<4]
            chamfers=[f for f in p[port].Faces if isinstance(f.Surface,Part.Cone) and abs(f.CenterOfMass.x-(38 if kind=='hip' else 39))<4 and f.CenterOfMass.y*sign>0 and f.distToShape(wire)[0]<.6]
            entry=bool(cyl(p[end],2.48)) if kind=='arm' else gaps[1]<=.5
            ok=bool(gaps[0]<=.5 and seat<=.5 and sleeve<=.5 and guide and chamfers and entry and wire.isValid() and len(wire.Solids)==1 and min(angles)>=(15 if kind=='hip' else 12))
            routes[n]=dict(clear=ok,lead_mm=lead,jacket_mm=2*r,terminal_centers_mm=ends,board_end_gap_mm=gaps[0],limb_seat_gap_mm=seat,
                guide_gap_mm=sleeve,guide_bores=len(guide),chamfers=len(chamfers),min_bend_mm=min(angles))
            print(n,routes[n],flush=True)
    result=dict(assembly=sha(FULL),mounts=mount,paths=routes,umbilical_ends=ends_umbilical,umbilical_bounds=fitbox(cable).tolist(),
        method='Full diameter trunk and head probes. Limb coverage from board edges through actual shell ports to the recessed femur pocket and inside the forearm, plus the external knee harness. OEM internal contacts and conductor termination details are outside this mechanical envelope test.',
        unresolved=[k for k,x in routes.items() if not x['clear']])
    write(DIR/'hardware.json',result)
if __name__=='__main__':hardware(load())
