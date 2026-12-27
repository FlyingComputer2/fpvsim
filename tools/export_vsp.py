"""Offline FPVSim design -> OpenVSP 3 XML (file version 5)."""
import argparse
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

child = ET.SubElement


def number(x, low, high):
    if type(x) not in (int, float) or not math.isfinite(x) or not low <= x <= high:
        raise ValueError(f"Expected number in [{low}, {high}], got {x!r}")
    return x


def params(container, group, **values):
    node = child(container, group)
    for key, value in values.items():
        child(node, key, Value=str(value))


def named(node, name):
    pc = child(node, "ParmContainer")
    child(pc, "Name").text = name
    return pc


def control(parent, spec, register):
    start, end = spec["eta"]
    number(start, 0, 1)
    number(end, 0, 1)
    if start >= end:
        raise ValueError("Control span must increase from root to tip")
    width = 1 - number(spec["hinge_chord"], 0.001, 0.999)
    sub = child(parent, "SubSurface")
    pc = named(sub, register(spec["id"]))
    params(pc, "SubSurface", MainSurfIndx=0)
    params(pc, "SS_Control", EtaFlag=1, EtaStart=start, EtaEnd=end,
           LE_Flag=0, Abs_Rel_Flag=1, SE_Const_Flag=1,
           Length_C_Start=width, Length_C_End=width)
    child(child(sub, "SubSurfaceInfo"), "Type").text = "3"  # SS_CONTROL


def wing(geom, part):
    root = number(part["root_m"], 1e-5, 1e6)
    tip = number(part["tip_m"], 1e-5, 1e6)
    span = number(part["span_m"], 1e-5, 1e6)
    sweep = number(part["sweep_deg"], -89, 89)
    dihedral = number(part["dihedral_deg"], -90, 90)
    code = part["naca"]
    if not re.fullmatch(r"[0-9]{4}", code) or int(code[2:]) == 0 or (
            code[0] != "0" and code[1] == "0"):
        raise ValueError("Expected a four-digit NACA section with positive thickness")
    wg = child(geom, "WingGeom")
    child(wg, "ParmContainer")
    surf = child(wg, "XSecSurf")
    for chord in (root, tip):
        section = child(surf, "XSec")
        params(child(section, "ParmContainer"), "XSec", Span=span, Root_Chord=root,
               Tip_Chord=chord, Sweep=sweep, Sweep_Location=0, Dihedral=dihedral)
        xs = child(section, "XSec")
        child(xs, "Type").text = "2"  # XSEC_WING
        child(xs, "GroupName").text = "XSec"
        child(child(xs, "DriverGroup"), "ChoiceVec").text = "1, 5, 6, "
        curve = child(xs, "XSecCurve")
        params(child(curve, "ParmContainer"), "XSecCurve", Chord=chord,
               Camber=int(code[0])/100, CamberLoc=int(code[1])/10 or 0.4,
               ThickChord=int(code[2:])/100)
        child(child(curve, "XSecCurve"), "Type").text = "7"  # XS_FOUR_SERIES


def export(design):
    if design["design_version"] != 1 or not design["envelope"]:
        raise ValueError("Expected design version 1 and a nonempty envelope")
    ids = set()

    def register(name):
        if not isinstance(name, str) or not name.strip() or name in ids:
            raise ValueError(f"Invalid or duplicate component ID {name!r}")
        ids.add(name)
        return name

    doc = ET.Element("Vsp_Geometry")
    child(doc, "Version").text = "5"
    vehicle = child(doc, "Vehicle")
    named(vehicle, design["name"])
    for part in design["envelope"]:
        shape = part["shape"]
        kind, type_id = {"wing": ("Wing", 5), "pod": ("Pod", 3)}[shape]
        density = design["materials"][part["material"]]["density_kg_m3"]
        geom = child(vehicle, "Geom")
        pc = named(geom, register(part["id"]))
        x, y, z = [number(v, -1e6, 1e6) for v in part["origin_m"]]
        # Design axes are forward/right/down. OpenVSP uses aft/right/up.
        params(pc, "XForm", X_Rel_Location=-x, Y_Rel_Location=y, Z_Rel_Location=-z,
               X_Rel_Rotation=number(part.get("roll_deg", 0), -180, 180), Origin=0)
        params(pc, "Mass_Props", Density=number(density, 1e-9, 1e12), Shell_Flag=0)
        mirror = part.get("mirror", False)
        if type(mirror) is not bool:
            raise ValueError("mirror must be boolean")
        params(pc, "Sym", Sym_Planar_Flag=2 if mirror else 0)
        base = child(geom, "GeomBase")
        child(base, "TypeName").text = kind
        child(base, "TypeID").text = str(type_id)
        child(base, "TypeFixed").text = "1"
        child(base, "ParentID").text = "NONE"
        data = child(geom, "Geom")
        child(data, "Set_List").text = "1, 1, 0, " + "0, " * 20
        subs = child(data, "SubSurfaces")
        if shape == "pod":
            if part.get("controls"):
                raise ValueError("Controls require a wing")
            length = number(part["length_m"], 1e-5, 1e6)
            diameter = number(part["diameter_m"], length/1000, length)
            params(pc, "Design", Length=length, FineRatio=length/diameter)
        else:
            wing(geom, part)
            for spec in part.get("controls", []):
                control(subs, spec, register)
    ET.indent(doc)
    return ET.tostring(doc, encoding="utf-8", xml_declaration=True) + b"\n"


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("design", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    if args.output.suffix != ".vsp3" or args.design.resolve() == args.output.resolve():
        cli.error("Choose a distinct .vsp3 output file")
    try:
        args.output.write_bytes(export(json.loads(args.design.read_text(encoding="utf-8"))))
    except (KeyError, TypeError, ValueError, OSError) as error:
        cli.error(str(error))
