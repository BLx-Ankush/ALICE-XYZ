"""M3 horizontal terminal hardware in STEP frame. Includes barrel and short wire exit."""
import FreeCAD as App,Part
V=App.Vector
def lug(x,y,sign):
    # sign is the outward fastener direction in STEP +Y. OD 5.7, cable folds over terminal.
    a=V(0,sign,0)
    o=V(x,y+3.5*sign,4.64)
    disk=Part.makeCylinder(2.85,.6,o,a)
    plate=Part.makeBox(3.6,.6,3.9,V(x-1.8,min(o.y,o.y+.6*sign),4.64))
    screw=Part.makeCylinder(2.75,1.8,o+a*.6,a)
    barrel=Part.makeCylinder(1.36,6,V(x,o.y+.25*sign,8.16),-a)
    lead=Part.makeCylinder(1.06,5,V(x,o.y-5.75*sign,8.16),-a)
    v=disk.fuse(plate).fuse(screw).fuse(barrel).fuse(lead).removeSplitter()
    assert v.isValid() and len(v.Solids)==1
    return v

