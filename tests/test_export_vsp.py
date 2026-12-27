import importlib.util
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from tools.export_vsp import export

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def value(node, path):
    return float(node.find(path).attrib["Value"])


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.design = json.loads((EXAMPLES / "trainer.design.json").read_text())
        self.data = export(self.design)
        root = ET.fromstring(self.data)
        self.parts = {p.findtext("ParmContainer/Name"): p for p in root.findall("Vehicle/Geom")}

    def test_fixture(self):
        self.assertEqual(self.data, (EXAMPLES / "trainer.vsp3").read_bytes())
        self.assertEqual(set(self.parts), {"Fuselage", "Wing", "Tail", "Fin"})
        pod = self.parts["Fuselage"].find("ParmContainer")
        self.assertAlmostEqual(value(pod, "XForm/X_Rel_Location"), -0.25)
        self.assertAlmostEqual(value(pod, "XForm/Z_Rel_Location"), -0.035)
        self.assertAlmostEqual(value(pod, "Design/FineRatio"), 1 / 0.12)
        self.assertEqual(value(pod, "Mass_Props/Density"), 28)
        fin = self.parts["Fin"].find("ParmContainer")
        self.assertEqual(value(fin, "Mass_Props/Density"), 20)
        self.assertEqual(value(fin, "XForm/X_Rel_Rotation"), 90)
        self.assertEqual(value(fin, "Sym/Sym_Planar_Flag"), 0)
        wing = self.parts["Wing"]
        self.assertEqual(value(wing, "ParmContainer/Sym/Sym_Planar_Flag"), 2)
        root, tip = wing.findall("WingGeom/XSecSurf/XSec")
        self.assertEqual(value(root, "ParmContainer/XSec/Tip_Chord"), 0.22)
        self.assertEqual(value(tip, "ParmContainer/XSec/Tip_Chord"), 0.16)
        self.assertEqual(value(tip, "ParmContainer/XSec/Span"), 0.6)
        self.assertEqual(value(tip, "XSec/XSecCurve/ParmContainer/XSecCurve/Camber"), 0.02)

    def test_controls(self):
        for part in self.design["envelope"][1:]:
            spec = part["controls"][0]
            sub = self.parts[part["id"]].find("Geom/SubSurfaces/SubSurface")
            self.assertEqual(sub.findtext("SubSurfaceInfo/Type"), "3")
            self.assertEqual(sub.findtext("ParmContainer/Name"), spec["id"])
            pc = sub.find("ParmContainer/SS_Control")
            self.assertEqual([value(pc, "EtaStart"), value(pc, "EtaEnd")], spec["eta"])
            self.assertAlmostEqual(value(pc, "Length_C_Start"), 1 - spec["hinge_chord"])

    def test_invalid(self):
        part = self.design["envelope"][1]
        for obj, key, bad in [(part, "id", "Fin"), (part, "span_m", -0.1),
                              (part, "material", "unknown"), (part, "naca", "0000"),
                              (part["controls"][0], "eta", [0.8, 0.4]),
                              (part["controls"][0], "hinge_chord", 1.1),
                              (self.design["materials"]["foam"], "density_kg_m3", 0)]:
            old = obj[key]
            obj[key] = bad
            with self.assertRaises((ValueError, KeyError)):
                export(self.design)
            obj[key] = old

    @unittest.skipUnless(importlib.util.find_spec("openvsp"), "requires OpenVSP Python API")
    def test_native_import(self):
        import openvsp as vsp
        vsp.ClearVSPModel()
        vsp.ReadVSPFile(str(EXAMPLES / "trainer.vsp3"))
        vsp.Update()
        geoms = {vsp.GetGeomName(g): g for g in vsp.FindGeoms()}
        self.assertEqual(set(geoms), set(self.parts))
        for part in self.design["envelope"]:
            gid = geoms[part["id"]]
            density = self.design["materials"][part["material"]]["density_kg_m3"]
            self.assertAlmostEqual(vsp.GetParmVal(gid, "Density", "Mass_Props"), density)
            if part["shape"] == "wing":
                self.assertAlmostEqual(vsp.GetParmVal(gid, "Span", "XSec_1"), part["span_m"])
                self.assertAlmostEqual(vsp.GetParmVal(gid, "Root_Chord", "XSec_1"), part["root_m"])
                self.assertAlmostEqual(vsp.GetParmVal(gid, "Tip_Chord", "XSec_1"), part["tip_m"])
                self.assertEqual(vsp.GetNumSubSurf(gid), 1)
                sub = vsp.GetSubSurf(gid, 0)
                self.assertEqual(vsp.GetSubSurfType(sub), vsp.SS_CONTROL)
                control = part["controls"][0]
                self.assertAlmostEqual(vsp.GetParmVal(sub, "EtaStart", "SS_Control"), control["eta"][0])
                self.assertAlmostEqual(vsp.GetParmVal(sub, "Length_C_Start", "SS_Control"),
                                       1 - control["hinge_chord"])
