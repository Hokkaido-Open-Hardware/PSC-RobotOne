"""FreeCAD 26.3. Run with runpy.run_path(path, run_name="__main__").
Use GEAR_OUTPUT or main(output_dir, overrides) to generate a new variant.
"""
import FreeCAD as App
import Draft
import InvoluteGearFeature
import Mesh
import MeshPart
import Part

import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory, NamedTemporaryFile
from shutil import copyfileobj

V = App.Vector
HERE = Path(__file__).resolve().parent
ASSEMBLY = "Internal_Gear_Assembly"
PARAMETERS = [
    ("Module", "1.0 mm", "Normal module"),
    ("PressureAngle", "20 deg", "Transverse pressure angle"),
    ("RingTeeth", "80", "Internal gear teeth"),
    ("PinionTeeth", "20", "Pinion teeth"),
    ("GearWidth", "10 mm", "Face width"),
    ("Backlash", "0.20 mm", "Total circular backlash at pitch circles"),
    ("OuterDiameter", "90 mm", "Outside of ring"),
    ("ShaftDiameter", "3.5 mm", "M3 through bore"),
    ("PlateThickness", "3 mm", "Base plate"),
    ("HubDiameter", "10 mm", "Center hub outside diameter"),
    ("HubThickness", "10 mm", "Hub height including plate"),
    ("FlangeHoleCount", "3", "Pendulum / rotor mounting pattern"),
    ("FlangeHoleDiameter", "2.3 mm", "M2 clearance from Pendulum.FCStd"),
    ("HeadRecessDiameter", "4.6 mm", "M2 head clearance including tool access"),
    ("HeadRecessDepth", "1.4 mm", "From inside face of plate"),
    ("PinionAngle", "0 deg", "Assembly input angle, same rotation sense"),
    ("FlangePCD", "12 mm", "Rotor pitch circle diameter"),
    ("RingPitch", "=Module * RingTeeth / 2", "Ring pitch radius"),
    ("PinionPitch", "=Module * PinionTeeth / 2", "Pinion pitch radius"),
    ("CenterDistance", "=RingPitch - PinionPitch", "Shaft spacing"),
    ("Reduction", "=RingTeeth / PinionTeeth", "Input / output speed"),
]
MOTOR_PARAMETERS = [
    ("MotorFlangeDiameter", "25 mm", "Twice pendulum end radius"),
    ("MotorFlangeThickness", "5.5 mm", "Pendulum thickness beyond teeth"),
    ("MotorPCD", "12 mm", "2208-100T rotor, three holes at 120 deg"),
    ("MotorHoleDiameter", "2.3 mm", "M2 clearance"),
    ("MotorHeadDiameter", "4.6 mm", "Pendulum head and driver clearance"),
    ("MotorWebThickness", "3.4 mm", "M2x6 seat to rotor face"),
    ("BossReliefDiameter", "9.4 mm", "Rotor boss clearance"),
    ("BossReliefDepth", "2.2 mm", "Straight part of boss clearance"),
]


def dimensions(doc, values, with_pinion):
    sheet = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    for col, label, width in zip("ABC", ("Parameter", "Value", "Description"), (175, 110, 340)):
        sheet.set(col + "1", label)
        sheet.setColumnWidth(col, width)
    rows = PARAMETERS + MOTOR_PARAMETERS if with_pinion else PARAMETERS
    for i, (name, value, note) in enumerate(rows, 2):
        sheet.set(f"A{i}", name)
        sheet.set(f"B{i}", str(values.get(name, value)))
        sheet.setAlias(f"B{i}", name)
        sheet.set(f"C{i}", note)
    sheet.setBackground("B2:B18", (0.83, 0.94, 1.0))
    if with_pinion:
        sheet.setBackground("B23:B30", (0.83, 0.94, 1.0))
    doc.recompute()
    return sheet


def cylinder(doc, name, radius, height, z="0 mm"):
    obj = doc.addObject("Part::Cylinder", name)
    obj.setExpression("Radius", radius)
    obj.setExpression("Height", height)
    obj.setExpression("Placement.Base.z", z)
    obj.Visibility = False
    return obj


def boolean(doc, operation, name, base, tool):
    result = doc.addObject("Part::" + operation, name)
    result.Base, result.Tool = base, tool
    result.Refine = True
    result.Visibility = False
    return result


def teeth(doc, internal):
    prefix = "Ring" if internal else "Pinion"
    profile = InvoluteGearFeature.makeInvoluteGear(prefix + "Involute")
    profile.ExternalGear = not internal
    profile.setExpression("NumberOfTeeth", "Dimensions." + prefix + "Teeth")
    profile.setExpression("Modules", "Dimensions.Module")
    profile.setExpression("PressureAngle", "Dimensions.PressureAngle")
    profile.ProfileShiftCoefficient = 0
    profile.AddendumCoefficient = 1
    profile.DedendumCoefficient = 1.25
    profile.RootFilletCoefficient = .125 if internal else .25
    # The short ring flank uses a single quartic, the longer pinion flank two cubics.
    profile.HighPrecision = not internal
    profile.Visibility = False
    # Rotate the two copies by +/- j/(4r). Widen the ring space and narrow
    # the pinion tooth. At zero input both centerlines coincide along +X.
    phase = "180 deg / Dimensions.RingTeeth" if internal else "0 deg"
    trim = f"Dimensions.Backlash / (4 * Dimensions.{prefix}Pitch) * 180 deg / pi"
    sides = []
    for side, sign in (("Left", "-"), ("Right", "+")):
        extrusion = doc.addObject("Part::Extrusion", prefix + side)
        extrusion.Base = profile
        extrusion.Dir = V(0, 0, 1)
        extrusion.Solid = True
        extrusion.setExpression("LengthFwd", "Dimensions.GearWidth")
        extrusion.setExpression("Placement.Rotation.Angle", f"{phase} {sign} {trim}")
        if internal:
            extrusion.setExpression("Placement.Base.z", "Dimensions.PlateThickness")
        extrusion.Visibility = False
        sides.append(extrusion)
    return boolean(doc, "Fuse" if internal else "Common", prefix + "TeethSolid", *sides)


def flange(doc, blank):
    # Use one stepped tool. Extending the top past the hub also opens the
    # three overlapping scallops so the screw and driver can enter axially.
    bore = cylinder(doc, "FlangeBore", "Dimensions.FlangeHoleDiameter / 2",
                    "Dimensions.PlateThickness + 1 mm", "-1 mm")
    recess = cylinder(doc, "HeadRecess", "Dimensions.HeadRecessDiameter / 2",
                      "Dimensions.HubThickness + 1 mm",
                      "Dimensions.PlateThickness - Dimensions.HeadRecessDepth")
    for obj in (bore, recess):
        obj.setExpression("Placement.Base.x", "Dimensions.FlangePCD / 2")
    tool = boolean(doc, "Fuse", "FlangeTool", bore, recess)
    pattern = Draft.make_polar_array(tool, number=3, axis=V(0, 0, 1), use_link=False)
    pattern.Label = "Pendulum mounting holes"
    pattern.setExpression("NumberPolar", "Dimensions.FlangeHoleCount")
    pattern.Visibility = False
    return boolean(doc, "Cut", "PendulumFlange", blank, pattern)


def motor_flange(doc, pinion):
    top = "Dimensions.GearWidth + Dimensions.MotorFlangeThickness"
    disk = cylinder(doc, "MotorFlange", "Dimensions.MotorFlangeDiameter / 2",
                    "Dimensions.MotorFlangeThickness", "Dimensions.GearWidth")
    # Match the pendulum R2.5 on the rotor side. Leave a flat land over
    # the tooth tips by limiting the opposite round to R1.
    rounded = doc.addObject("Part::Fillet", "FlangeRounds")
    rounded.Base = disk
    rounded.Edges = [(2, 1., 1.), (3, 2.5, 2.5)]
    rounded.Visibility = False
    blank = boolean(doc, "Fuse", "FlangedPinion", pinion, rounded)

    # Print motor face down. A 45 degree roof joins the boss pocket to the bore.
    floor = top + " - Dimensions.BossReliefDepth"
    relief = cylinder(doc, "BossRelief", "Dimensions.BossReliefDiameter / 2",
                      "Dimensions.BossReliefDepth + 1 mm", floor)
    taper = doc.addObject("Part::Cone", "BoreTransition")
    taper.setExpression("Radius1", "Dimensions.ShaftDiameter / 2")
    taper.setExpression("Radius2", "Dimensions.BossReliefDiameter / 2")
    taper.setExpression("Height", "Radius2 - Radius1")
    taper.setExpression("Placement.Base.z", floor + " - Height")
    taper.Visibility = False
    pocket = boolean(doc, "Fuse", "BossTool", relief, taper)
    blank = boolean(doc, "Cut", "RotorSeat", blank, pocket)

    hole = cylinder(doc, "MotorHole", "Dimensions.MotorHoleDiameter / 2",
                    top + " + 2 mm", "-1 mm")
    head = cylinder(doc, "MotorHead", "Dimensions.MotorHeadDiameter / 2",
                    top + " - Dimensions.MotorWebThickness + 1 mm", "-1 mm")
    for obj in (hole, head):
        obj.setExpression("Placement.Base.x", "Dimensions.MotorPCD / 2")
    tool = boolean(doc, "Fuse", "MotorTool", hole, head)
    pattern = Draft.make_polar_array(tool, number=3, axis=V(0, 0, 1), use_link=False)
    pattern.Label = "2208-100T rotor mounting holes"
    pattern.Visibility = False
    return boolean(doc, "Cut", "MotorMount", blank, pattern)


def gear(doc, name, internal, assembly):
    profile = teeth(doc, internal)
    if internal:
        stock = cylinder(doc, "RingStock", "Dimensions.OuterDiameter / 2",
                         "Dimensions.PlateThickness + Dimensions.GearWidth")
        ring = boolean(doc, "Cut", "InternalTeeth", stock, profile)
        hub = cylinder(doc, "RingHub", "Dimensions.HubDiameter / 2",
                       "Dimensions.HubThickness - Dimensions.PlateThickness",
                       "Dimensions.PlateThickness")
        blank = flange(doc, boolean(doc, "Fuse", "RingWithHub", ring, hub))
    else:
        # Limit any Bezier endpoint overshoot to the specified addendum radius.
        limit = cylinder(doc, "TipCircle", "Dimensions.PinionPitch + Dimensions.Module",
                         "Dimensions.GearWidth + 2 mm", "-1 mm")
        blank = motor_flange(doc, boolean(doc, "Common", "LimitedTips", profile, limit))
    height = "Dimensions.HubThickness" if internal else "Dimensions.GearWidth + Dimensions.MotorFlangeThickness"
    bore = cylinder(doc, "RingBore" if internal else "PinionBore",
                    "Dimensions.ShaftDiameter / 2", height + " + 2 mm", "-1 mm")
    result = boolean(doc, "Cut", name, blank, bore)
    if assembly:
        if not internal:
            result.setExpression("Placement.Base.x", "Dimensions.CenterDistance")
            result.setExpression("Placement.Base.z", "Dimensions.PlateThickness + 0.2 mm")
        result.setExpression("Placement.Rotation.Angle", "Dimensions.PinionAngle" +
                             (" / Dimensions.Reduction" if internal else ""))
    doc.recompute()
    result.Visibility = True
    if App.GuiUp:
        view = result.ViewObject
        view.ShapeColor = (0.36, 0.63, 0.76) if internal else (0.97, 0.58, 0.16)
        view.LineColor = (0.10, 0.18, 0.22) if internal else (0.31, 0.15, 0.05)
        view.LineWidth = 1.0
        view.Deviation = 0.10
        view.AngularDeflection = 4.0
    return result


def verify(doc, parts):
    doc.recompute()
    s = doc.Dimensions
    width = s.GearWidth.Value
    plate = s.PlateThickness.Value
    for name, internal in parts:
        obj = doc.getObject(name)
        shape = obj.Shape
        assert obj.Visibility and shape.isValid() and len(shape.Solids) == 1
        x, z = (s.CenterDistance.Value, plate + .2) if len(parts) == 2 and not internal else (0, 0)
        bounds = shape.optimalBoundingBox(False)
        assert abs(bounds.ZMin - z) < 1e-5
        top = width + (plate if internal else s.MotorFlangeThickness.Value)
        assert abs(bounds.ZMax - z - top) < 1e-5
        r = s.ShaftDiameter.Value / 2
        circles = [e.Curve for e in shape.Edges if e.isClosed() and isinstance(e.Curve, Part.Circle)]
        bore_end = s.HubThickness.Value
        if not internal:
            boss = s.BossReliefDiameter.Value / 2
            bore_end = top - s.BossReliefDepth.Value - (boss - r)
            web = s.MotorWebThickness.Value
            head = s.MotorHeadDiameter.Value / 2
            pitch_radius = s.MotorPCD.Value / 2
            assert boss > r and bore_end > 0 and s.BossReliefDepth.Value < web < top
            assert pitch_radius > boss + s.MotorHoleDiameter.Value / 2
            assert pitch_radius - head > max(r, boss - (web - s.BossReliefDepth.Value))
            assert pitch_radius + head < s.PinionPitch.Value - 1.25 * s.Module.Value
            assert s.MotorFlangeDiameter.Value / 2 - 1 >= s.PinionPitch.Value + s.Module.Value
        for h in (0, bore_end):
            assert any((c.Location - V(x, 0, z + h)).Length < 1e-6
                       and abs(c.Radius - r) < 1e-6 for c in circles)
        print(name, "finished bore radius", r)
        for h in (.01, bore_end - .01):
            assert not shape.isInside(V(x + r - .01, 0, z + h), 1e-7, True)
            assert shape.isInside(V(x + r + .01, 0, z + h), 1e-7, True)
        pitch = (s.RingPitch if internal else s.PinionPitch).Value
        count = int(s.RingTeeth if internal else s.PinionTeeth)
        circle = Part.makeCircle(pitch, V(x, 0, z + width / 2 + (plate if internal else 0)))
        angles = sorted(math.atan2(v.Y, v.X - x) for v in circle.section(shape).Vertexes)
        assert len(angles) == 2 * count
        span = pitch * (angles[count] - angles[count - 1])
        target = (math.pi * s.Module.Value + (1 if internal else -1) * s.Backlash.Value) / 2
        assert abs(span - target) < .001, (name, span, target)
        print(name, "pitch span", span, "volume", shape.Volume)
        if internal:
            seat = plate - s.HeadRecessDepth.Value
            assert seat > 0 and s.FlangePCD.Value / 2 - s.HeadRecessDiameter.Value / 2 > r
            for i in range(int(s.FlangeHoleCount)):
                a = 2 * math.pi * i / int(s.FlangeHoleCount)
                center = V(math.cos(a), math.sin(a), 0) * (s.FlangePCD.Value / 2)
                for h, diameter in [(0, s.FlangeHoleDiameter), (seat, s.FlangeHoleDiameter),
                                    (seat, s.HeadRecessDiameter)]:
                    assert any((c.Location - center - V(0, 0, h)).Length < 1e-6
                               and abs(2 * c.Radius - diameter.Value) < 1e-6 for c in circles)
            assert abs(bounds.XMax - s.OuterDiameter.Value / 2) < 1e-5
            assert shape.isInside(V(s.CenterDistance.Value, 0, plate - .01), 1e-7, True)
            assert not shape.isInside(V(s.CenterDistance.Value, 0, plate + .01), 1e-7, True)
    if len(parts) == 2:
        ring, pinion = [doc.getObject(name).Shape for name, _ in parts]
        assert ring.distToShape(pinion)[0] > 0
        assert s.CenterDistance.Value > s.HubDiameter.Value / 2 + s.PinionPitch.Value + s.Module.Value


def export_mesh(shape, path):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.002,
                                  AngularDeflection=.09, Relative=False)
    mesh.write(str(path))
    mesh = Mesh.Mesh(str(path))
    assert mesh.isSolid() and mesh.countComponents() == 1
    assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
    assert not mesh.hasNonUniformOrientedFacets()
    assert abs(mesh.Volume / shape.Volume - 1) < .001
    print(path.name, mesh.CountFacets, "triangles")


def main(output_dir=None, overrides=None):
    out = Path(output_dir or os.environ.get("GEAR_OUTPUT", HERE)).resolve()
    out.mkdir(parents=True, exist_ok=True)
    values = overrides or {}
    if set(values) - {row[0] for row in PARAMETERS[:15] + MOTOR_PARAMETERS}:
        raise ValueError("Use input names from Dimensions")
    ring, pinion = "Internal_Gear", "Pinion_Gear"
    files = [n + ".FCStd" for n in (ring, pinion, ASSEMBLY)] + [n + ".stl" for n in (ring, pinion)]
    with TemporaryDirectory() as work:
        for title in (pinion, ring, ASSEMBLY):
            assembly = title == ASSEMBLY
            parts = [(ring, True), (pinion, False)] if assembly else [(title, title == ring)]
            doc = App.newDocument(title)
            try:
                dimensions(doc, values, title != ring)
                for name, internal in parts:
                    obj = gear(doc, name, internal, assembly)
                verify(doc, parts)
                if App.GuiUp:
                    import FreeCADGui as Gui
                    view = Gui.activeDocument().activeView()
                    view.setCameraOrientation(App.Rotation(V(1, 0, 0), 28))
                    view.fitAll()
                path = Path(work) / (title + ".FCStd")
                doc.saveAs(str(path))
                if not assembly:
                    export_mesh(obj.Shape, Path(work) / (title + ".stl"))
            finally:
                App.closeDocument(doc.Name)
            doc = App.openDocument(str(path))
            try:
                verify(doc, parts)
            finally:
                App.closeDocument(doc.Name)
        for filename in files:
            with NamedTemporaryFile(dir=out, delete=False) as tmp:
                with (Path(work) / filename).open("rb") as src:
                    copyfileobj(src, tmp)
            Path(tmp.name).chmod(0o644)
            os.replace(tmp.name, out / filename)


if __name__ == "__main__":
    main()
