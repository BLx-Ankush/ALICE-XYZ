from layout import *
b=p.LoadBoard(str(T/'placed.kicad_pcb'))
tr,vs=json.loads((T/'wide.json').read_text())
for n,w,z,x,y,X,Y in tr:
    if idx==2 and (n,x,y,X,Y) in [('BOOT0',22.5,38.875,22.375,38.875),('FB_L',39.25,25.75,39.25,25.875)]:continue
    t=p.PCB_TRACK(b);t.SetNet(b.FindNet('/'+n));t.SetLayer(p.B_Cu if z else p.F_Cu)
    t.SetWidth(p.FromMM(w));t.SetStart(xy(x,y));t.SetEnd(xy(X,Y));b.Add(t)
for n,x,y in vs:
    if idx==2 and n=='GND' and (x,y)==(23,35):continue  # No opposite plane island at this stitch
    t=p.PCB_VIA(b);t.SetNet(b.FindNet('/'+n));t.SetPosition(xy(x,y));t.SetWidth(p.FromMM(.55));t.SetDrill(p.FromMM(.25));t.SetLayerPair(p.F_Cu,p.B_Cu);b.Add(t)
for layer in [p.B_Cu,p.F_Cu]:
    z=p.ZONE(b);z.SetLayer(layer);z.SetNet(b.FindNet('/GND'));z.SetLocalClearance(p.FromMM(.2));z.SetMinThickness(p.FromMM(.18));z.SetPadConnection(p.ZONE_CONNECTION_FULL)
    for x,y in [(-4,-4),(89,-4),(89,69),(-4,69)]:z.AppendCorner(xy(x,y),-1)
    b.Add(z)
def legend(x,y,label,size=.8,back=False,rot=0):
    m=p.PCB_TEXT(b);m.SetLayer(p.B_SilkS if back else p.F_SilkS);m.SetMirrored(back);m.SetText(label)
    m.SetPosition(xy(x,y));m.SetTextSize(p.VECTOR2I(p.FromMM(size),p.FromMM(size)))
    m.SetTextThickness(p.FromMM(size*.16));m.SetTextAngle(p.EDA_ANGLE(rot,p.DEGREES_T));b.Add(m)
from board import marks
for args in marks:legend(*args)
b.BuildListOfNets()
b.BuildConnectivity()
p.ZONE_FILLER(b).Fill(b.Zones())
p.SaveBoard(str(B/(name+'.kicad_pcb')),b)
# Specify finished copper and keep the 1.60 mm total stack.
out=B/(name+'.kicad_pcb')
stack="""(stackup
    (layer "F.SilkS" (type "Top Silk Screen"))
    (layer "F.Paste" (type "Top Solder Paste"))
    (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
    (layer "F.Cu" (type "copper") (thickness 0.07))
    (layer "dielectric 1" (type "core") (thickness 1.44) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
    (layer "B.Cu" (type "copper") (thickness 0.07))
    (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
    (layer "B.Paste" (type "Bottom Solder Paste"))
    (layer "B.SilkS" (type "Bottom Silk Screen"))
    (copper_finish "ENIG")
    (dielectric_constraints no)
)"""
if head:stack=stack.replace('0.07)','0.035)').replace('1.44)','0.91)')
old=out.read_text(encoding='utf8')
assert '(stackup' not in old
out.write_text(old.replace('(thickness 1.6)','(thickness 1)' if head else '(thickness 1.6)').replace('(setup','(setup\n'+stack,1),encoding='utf8')
