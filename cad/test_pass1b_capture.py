"""Negative controls and persisted-assembly checks. Run with FreeCAD Python."""
import FreeCAD as App
import unittest

import Part
import build_pass1b_head as head
import verify_pass1b_head as verify
import stewart_ik as ik

V = App.Vector


class CaptureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        doc = App.openDocument(str(head.HEAD_SUBASM_FCSTD))
        try:
            cls.model = {o.Name: (o.Shape.copy(), "") for o in doc.Objects}
        finally:
            App.closeDocument(doc.Name)
        cls.sol = ik.solve_stewart_ik()
        cls.center = head.np_to_vec(cls.sol["B"][0])

    def audit(self, **changes):
        parts = dict(self.model)
        parts.update({key: (shape, "") for key, shape in changes.items()})
        return verify.audit_end(parts, "stewart_1", "base", self.center)

    def test_saved_subassembly(self):
        for i in range(6):
            for end, key in (("base", "B"), ("head", "P")):
                with self.subTest(leg=i+1, end=end):
                    verify.audit_end(self.model, f"stewart_{i+1}", end,
                                     head.np_to_vec(self.sol[key][i]), test_limits=True)

    def test_offset_below_old_threshold(self):
        rod = self.model["stewart_1_tie_rod"][0].copy()
        rod.translate(V(.03, 0, 0))
        self.assertLess(rod.distToShape(self.model["stewart_1_ball_base"][0])[0], .30)
        with self.assertRaisesRegex(ValueError, "Off-center"):
            self.audit(stewart_1_tie_rod=rod)

    def test_open_eye(self):
        rod = self.model["stewart_1_tie_rod"][0]
        eye = min((f for f in rod.Faces if isinstance(f.Surface, Part.Cylinder)
                   and abs(f.Surface.Radius-3.6) < 1e-5),
                  key=lambda f: (f.CenterOfMass-self.center).Length)
        axis = eye.Surface.Axis
        radial = axis.cross(head.np_to_vec(self.sol["P"][0])-self.center)
        radial.normalize()
        slot = Part.makeCylinder(.45, 5., self.center, radial)
        with self.assertRaisesRegex(ValueError, "Off-center|retaining"):
            self.audit(stewart_1_tie_rod=rod.cut(slot))

    def test_short_stud(self):
        pin = self.model["stewart_1_linkage_pin"][0]
        nut = self.model["stewart_1_nut_base"][0]
        tip = nut.Solids[0].CenterOfMass
        shortened = pin.cut(Part.makeSphere(3., tip))
        with self.assertRaisesRegex(ValueError, "Short or discontinuous"):
            self.audit(stewart_1_linkage_pin=shortened)

    def test_unseated_shoulder_with_shank_still_touching(self):
        pin = self.model["stewart_1_linkage_pin"][0].copy()
        direction = self.model["stewart_1_nut_base"][0].Solids[0].CenterOfMass-self.center
        direction.normalize()
        pin.translate(direction*.03)
        self.assertLess(pin.distToShape(self.model["stewart_1_horn"][0])[0], .001)
        with self.assertRaisesRegex(ValueError, "Misplaced axial seat"):
            self.audit(stewart_1_linkage_pin=pin)

    def test_intrusion(self):
        rod = self.model["stewart_1_tie_rod"][0]
        obstruction = Part.makeSphere(2., rod.Solids[0].CenterOfMass)
        result = verify.check_interferences({"stewart_1_tie_rod": (rod, ""),
                                              "stewart_umbilical": (obstruction, "")}, "intrusion")
        self.assertFalse(result["passed"])
        self.assertGreater(result["max_rod_overlap_mm3"], verify.VOL_TOL)


if __name__ == "__main__":
    unittest.main(verbosity=2)
