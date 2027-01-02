"""Independent checks for the strict converter; optional actual pxr tests."""
from copy import deepcopy
import math
from pathlib import Path
import tempfile
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

import usd_kincheck_bridge as bridge

EXAMPLE = Path(__file__).resolve().parent.parent / "examples"


def source():
    return bridge.snapshot_json((EXAMPLE / "usd_rigid_tree.json").read_text(encoding="utf-8"))


def values(s):
    return tuple(float(v) for v in s.split())


def apply_origin(o, v):
    """Independent XYZW quaternion matrix, not bridge quaternion multiplication."""
    x,y,z,w = values(o.attrib["quat_xyzw"])
    t = values(o.attrib["xyz"])
    r = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
         (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
         (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    return tuple(t[i]+sum(r[i][k]*v[k] for k in range(3)) for i in range(3))


class SnapshotTests(unittest.TestCase):
    def almost(self, a, b):
        self.assertEqual(len(a), len(b))
        for x,y in zip(a,b):
            self.assertAlmostEqual(x,y,places=9)

    def test_si_up_axis_attachment_and_mass(self):
        tree = ET.fromstring(bridge.emit(source()))
        base, tip = tree.findall("link")[1:]
        root,joint = tree.findall("joint")
        self.assertEqual(tree.attrib["version"], "1.1")
        self.assertEqual(base.find("inertial/mass").attrib["value"], "2")
        self.assertEqual(tip.find("inertial/mass").attrib["value"], "1")
        i=tip.find("inertial/inertia").attrib
        self.almost(tuple(float(i[x]) for x in ("ixx","iyy","izz")), (0.0001,0.00015,0.0002))
        centre = apply_origin(tip.find("inertial/origin"), (0,0,0))
        world = apply_origin(root.find("origin"), apply_origin(joint.find("origin"), centre))
        # Original body COM is (11,20,0) cm, rotated from Y-up toward Z-up.
        self.almost(world, (.11,0,.2))
        geom = tip.find("collision")
        world_geom = apply_origin(root.find("origin"), apply_origin(joint.find("origin"), apply_origin(geom.find("origin"), (0,0,0))))
        self.almost(world_geom, (.1,0,.2))
        # Cylinder originally X-axis: +URDF Z tip is still +stage X.
        geom_end = apply_origin(root.find("origin"), apply_origin(joint.find("origin"), apply_origin(geom.find("origin"), (0,0,.015))))
        self.almost(geom_end, (.115,0,.2))
        self.almost(values(base.find("collision/geometry/box").attrib["size"]),(.02,.02,.02))
        self.assertEqual(joint.find("axis").attrib["xyz"],"0 0 1")
        lim = joint.find("limit").attrib
        self.almost((float(lim["lower"]),float(lim["upper"])),(-math.pi/2,math.pi/2))
        self.assertNotIn("effort", lim); self.assertNotIn("velocity",lim)

    def test_prismatic_metres(self):
        s=source(); s["joints"][0].update(type="prismatic", axis="X", lower=-5, upper=8)
        j=ET.fromstring(bridge.emit(s)).findall("joint")[1]
        self.assertEqual(j.attrib["type"], "prismatic")
        self.almost(tuple(float(j.find("limit").attrib[k]) for k in ("lower","upper")), (-.05,.08))

    def test_fixed_continuous(self):
        for kind, axis in (("fixed",None),("continuous","Y")):
            s=source();s["joints"][0].update(type=kind,axis=axis,lower=None,upper=None)
            j=ET.fromstring(bridge.emit(s)).findall("joint")[1]
            self.assertEqual(j.attrib["type"], kind);self.assertIsNone(j.find("limit"))

    def test_reject_bad_values_and_unsupported_semantics(self):
        mutations = [
            lambda s:s.update(schema="unknown"), lambda s:s.update(meters_per_unit=0), lambda s:s.update(kilograms_per_unit=float("nan")), lambda s:s.update(up_axis="X"),
            lambda s:s["bodies"][0].update(mass=0), lambda s:s["bodies"][0].update(diagonal_inertia=[1,1,4]), lambda s:s["bodies"][0].update(principal_axes_wxyz=[0,0,0,0]),
            lambda s:s["bodies"][0].update(extra="composition"), lambda s:s["bodies"][0]["geometry"][0].update(type="mesh"), lambda s:s["bodies"][0]["geometry"][0].update(dimensions=[0,1,1]),
            lambda s:s["joints"][0].update(type="spherical"), lambda s:s["joints"][0].update(body1="/Robot/Absent"), lambda s:s["joints"][0].update(axis="Q"),
            lambda s:s["joints"][0].update(lower=1), lambda s:s["joints"][0]["frame1"].update(translation=[0,0,0]), lambda s:s["joints"].clear(),
            lambda s:s["bodies"].append(deepcopy(s["bodies"][0])), lambda s:s["joints"].append({**s["joints"][0],"path":"/Robot/SecondParent"}),
            lambda s:s["bodies"][0].update(path="/Robot/Bad-Path"), lambda s:s["joints"][0].update(lower=float("inf")),
        ]
        for i, mutate in enumerate(mutations):
            with self.subTest(mutation=i):
                s=source();mutate(s)
                with self.assertRaises(bridge.BridgeError): bridge.emit(s)

    def test_binary_composition_preflight(self):
        for raw in ("PXR-USDC", "#usda 1.0\n( subLayers = [@other.usda@] )", "#usda 1.0\ndef Xform \"A\" ( references = </B> ) {}", "#usda 1.0\nfloat x.timeSamples = {}"):
            with self.assertRaises(bridge.BridgeError): bridge.preflight_usda(raw)
        with self.assertRaises(bridge.BridgeError): bridge.snapshot_json('{"schema": 1,"schema": 2}')

    def test_cli_no_partial_output(self):
        command=[sys.executable, str(Path(bridge.__file__).resolve())]
        ok=subprocess.run(command+[str(EXAMPLE/"usd_rigid_tree.json")],capture_output=True)
        self.assertEqual(ok.returncode,0,ok.stderr);ET.fromstring(ok.stdout)
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/"bad.usd"; f.write_bytes(b"PXR-USDC")
            failure=subprocess.run(command+[str(f)],capture_output=True)
            self.assertEqual(failure.returncode,2);self.assertEqual(failure.stdout,b"")


try:
    import pxr  # noqa: F401
    HAVE_PXR=True
except ImportError:
    HAVE_PXR=False


@unittest.skipUnless(HAVE_PXR, "optional official OpenUSD pxr bindings unavailable")
class OpenUsdTests(unittest.TestCase):
    almost = SnapshotTests.almost
    def test_real_usda_matches_snapshot_conversion(self):
        raw=(EXAMPLE/"usd_rigid_tree.usda").read_text(encoding="utf-8")
        real=ET.fromstring(bridge.emit(bridge.extract_usda(raw)))
        expected=ET.fromstring(bridge.emit(source()))
        # Names, XML topology, and numeric values (float schema rounding) agree.
        for a,b in zip(real.iter(),expected.iter(),strict=True):
            self.assertEqual(a.tag,b.tag);self.assertEqual(a.attrib.keys(),b.attrib.keys())
            for k in a.attrib:
                if k in ("xyz","quat_xyzw","size","radius","length","value","ixx","ixy","ixz","iyy","iyz","izz","lower","upper"):
                    self.almost(values(a.attrib[k]),values(b.attrib[k]))
                else: self.assertEqual(a.attrib[k],b.attrib[k])

    def test_real_prismatic_and_unbounded_revolute(self):
        raw=(EXAMPLE/"usd_rigid_tree.usda").read_text(encoding="utf-8")
        slide=raw.replace("PhysicsRevoluteJoint", "PhysicsPrismaticJoint").replace("-90", "-5").replace("= 90", "= 8")
        joint=ET.fromstring(bridge.emit(bridge.extract_usda(slide))).findall("joint")[1]
        self.assertEqual(joint.attrib["type"],"prismatic")
        self.almost(tuple(float(joint.find("limit").attrib[k]) for k in ("lower","upper")),(-.05,.08))
        free=raw.replace("        float physics:lowerLimit = -90\n", "").replace("        float physics:upperLimit = 90\n", "")
        joint=ET.fromstring(bridge.emit(bridge.extract_usda(free))).findall("joint")[1]
        self.assertEqual(joint.attrib["type"],"continuous")
        self.assertIsNone(joint.find("limit"))

    def test_reject_local_scale_even_if_world_scale_cancels(self):
        raw=(EXAMPLE/"usd_rigid_tree.usda").read_text(encoding="utf-8")
        raw=raw.replace('    def Xform "Base"', '    double3 xformOp:scale = (2, 2, 2)\n    uniform token[] xformOpOrder = ["xformOp:scale"]\n    def Xform "Base"')
        raw=raw.replace('uniform token[] xformOpOrder = ["xformOp:translate"]', 'double3 xformOp:scale = (0.5, 0.5, 0.5)\n        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]')
        with self.assertRaisesRegex(bridge.BridgeError, "scale, shear"):
            bridge.extract_usda(raw)

    def test_reject_unsupported_usda_prim_schema_and_transforms(self):
        raw=(EXAMPLE/"usd_rigid_tree.usda").read_text(encoding="utf-8")
        variants=[raw.replace('def Cube "Shape"','def Mesh "Shape"'),
                  raw.replace('"PhysicsRigidBodyAPI", "PhysicsMassAPI"','"PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsDriveAPI:angular"'),
                  raw.replace('"PhysicsRigidBodyAPI", "PhysicsMassAPI"','"PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI"'),
                  raw.replace('    kilogramsPerUnit = 0.5\n',''),
                  raw.replace('double3 xformOp:translate = (10, 0, 0)','double3 xformOp:translate = (10, 0, 0)\n        double3 xformOp:scale = (2, 2, 2)').replace('["xformOp:translate"]','["xformOp:translate", "xformOp:scale"]',1),
                  raw.replace('</Robot/Tip>','</Robot/Tip/Shape>'),
                  raw.replace('float physics:mass = 4','float physics:mass = 4\n        float physics:density = 2'),
                  raw.replace('float physics:mass = 4',''),
                  raw.replace('def Xform "Base" (','def Xform "Base" (\n        active = false'),
                  raw.replace('point3f physics:localPos1 = (0, -10, 0)','point3f physics:localPos1 = (0, 0, 0)'),
                  ]
        for i,v in enumerate(variants):
            with self.subTest(mutation=i):
                with self.assertRaises((bridge.BridgeError,RuntimeError)):
                    bridge.emit(bridge.extract_usda(v))


if __name__ == "__main__":
    unittest.main()
