"""Build with FreeCAD 26.3's Python, or from its Python console:
import runpy
runpy.run_path('/absolute/path/generate_wheel.py', run_name='__main__')

Defaults to the script directory. Set WHEEL_OUTPUT to an empty directory to
generate a variant without overwriting existing CAD files. Units are mm.
Z=0 is the outer rim edge. +Z points toward the stator. Positive wheel
offset places the motor contact face outward from the rim midplane.
"""
import FreeCAD as App

import math
import os
import re
from pathlib import Path
from tempfile import TemporaryDirectory

import Part
import Mesh
import MeshPart
import Sketcher

V = App.Vector
C = Sketcher.Constraint
HERE = Path(__file__).resolve().parent


def dimensions(doc):
    spec = dict(re.findall(r"^(\w+)\s*=\s*([\d.]+) mm", (HERE / "wheel_spec.txt")
                           .read_text(encoding="utf8"), re.M))
    sheet = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    sheet.set("A1", "Dimension")
    sheet.set("B1", "Value")
    sheet.set("C1", "Source / interpretation")
    row = 1

    def add(name, value, note):
        nonlocal row
        row += 1
        cell = f"B{row}"
        sheet.set(f"A{row}", name)
        sheet.set(cell, value)
        sheet.setAlias(cell, name)
        sheet.set(f"C{row}", note)

    derived = {
        "Rotor_Screw_Pitch": "=RotorPCD * sqrt(3) / 2",
        "Rim_Wall_Thickness": "=(RimOuterDiameter - RimInnerDiameter) / 2",
        "Web_Inset": "=RimWidth / 2 - WheelOffset - WebThickness",
        "Radial_Clearance": "=(RimInnerDiameter - MotorOuterDiameter) / 2",
    }
    for name, value in spec.items():
        if name not in derived:
            add(name.replace("_", ""), value + " mm", "wheel_spec.txt")
    for name, formula in derived.items():
        add(name.replace("_", ""), formula, f"Derived; specification {spec[name]} mm")
    for name, expr, note in [
        ("CavityDepth", "=RimWidth - WebInset - WebThickness", "Motor-side depth"),
        ("StatorProjection", "=MotorHeight - CavityDepth", "Beyond inner rim edge, excluding boss"),
    ]:
        add(name, expr, note)
    sheet.setColumnWidth("A", 200)
    sheet.setColumnWidth("B", 110)
    sheet.setColumnWidth("C", 385)
    doc.recompute()
    for name, value in spec.items():
        if abs(getattr(sheet, name.replace("_", "")).Value - float(value)) > 1e-6:
            raise ValueError(f"Inconsistent wheel_spec.txt dimension: {name}")
    return sheet


def bind(sketch, constraint, expression):
    i = sketch.addConstraint(constraint)
    sketch.setExpression(f"Constraints[{i}]", expression)


def circle(sketch, diameter, angle=None, pcd="RotorPCD"):
    center = V()
    if angle is not None:
        radius = getattr(sketch.Document.Dimensions, pcd).Value / 2
        center = V(radius * math.cos(math.radians(angle)),
                   radius * math.sin(math.radians(angle)), 0)
    i = sketch.addGeometry(Part.Circle(center, V(0, 0, 1), 1), False)
    if angle is None:
        sketch.addConstraint(C("Coincident", i, 3, -1, 1))
    else:
        bind(sketch, C("DistanceX", i, 3, center.x),
             f"Dimensions.{pcd} / 2 * cos({angle} deg)")
        if angle % 180 == 0:
            sketch.addConstraint(C("PointOnObject", i, 3, -1))
        else:
            bind(sketch, C("DistanceY", i, 3, center.y),
                 f"Dimensions.{pcd} / 2 * sin({angle} deg)")
    bind(sketch, C("Diameter", i, 2.0), "Dimensions." + diameter)


def build(doc):
    sheet = dimensions(doc)
    if sheet.WebInset.Value < 0 or sheet.CavityDepth.Value < 0:
        raise ValueError("Mounting plate lies outside the rim")

    body = doc.addObject("PartDesign::Body", "InWheelRim")
    profile = body.newObject("Sketcher::SketchObject", "RimSection")
    circle(profile, "RimOuterDiameter")
    circle(profile, "RimInnerDiameter")
    rim = body.newObject("PartDesign::Pad", "Barrel")
    rim.Profile = profile
    rim.setExpression("Length", "Dimensions.RimWidth")
    doc.recompute()

    # Outer rim edge at Z=0. Bolt heads seat on the near face of the web.
    web = body.newObject("Sketcher::SketchObject", "RotorPlateOutline")
    web.setExpression("Placement.Base.z", "Dimensions.WebInset")
    circle(web, "RimInnerDiameter")
    pad = body.newObject("PartDesign::Pad", "RotorMountingPlate")
    pad.Profile = web
    pad.setExpression("Length", "Dimensions.WebThickness")
    doc.recompute()

    holes = body.newObject("Sketcher::SketchObject", "RotorFastenersAndWindows")
    holes.setExpression("Placement.Base.z", "Dimensions.WebInset")
    circle(holes, "BossHole")
    for angle in range(0, 360, 120):
        circle(holes, "RotorHoleDiameter", angle)
    for angle in range(0, 360, 60):
        circle(holes, "WindowDiameter", angle, "WindowPCD")
    pocket = body.newObject("PartDesign::Pocket", "RotorMountingBores")
    pocket.Profile = holes
    pocket.Reversed = True
    pocket.setExpression("Length", "Dimensions.WebThickness")
    doc.recompute()
    for obj in [profile, rim, web, pad, holes]:
        obj.Visibility = False
    pocket.Visibility = True
    return body


def verify(doc):
    doc.recompute()
    for obj in doc.Objects:
        if "Invalid" in obj.State:
            raise ValueError(f"Invalid feature: {obj.Name}")
        if obj.TypeId == "Sketcher::SketchObject" and not obj.FullyConstrained:
            raise ValueError(f"Underconstrained: {obj.Name}")
    shape = doc.InWheelRim.Shape
    assert shape.isValid() and len(shape.Solids) == 1
    p = doc.Dimensions
    def mm(alias):
        return getattr(p, alias).Value

    width, outer, inner = map(mm, ("RimWidth", "RimOuterDiameter", "RimInnerDiameter"))
    web, motor = mm("WebThickness"), mm("MotorOuterDiameter")
    inset = mm("WebInset")
    contact = inset + web

    def close(a, b):
        assert abs(a - b) < 1e-5, (a, b)

    bounds = shape.optimalBoundingBox(False)
    close(bounds.XLength, outer)
    close(bounds.YLength, outer)
    close(bounds.ZMin, 0)
    close(bounds.ZLength, width)
    close(width/2 - contact, mm("WheelOffset"))
    close((outer - inner)/2, mm("RimWallThickness"))
    close((inner - motor)/2, mm("RadialClearance"))
    shell = Part.makeCylinder(motor/2, mm("MotorHeight"), V(0, 0, contact))
    boss = Part.makeCylinder(mm("RotorBossDiameter")/2, mm("RotorBossHeight"),
                             V(0, 0, contact), V(0, 0, -1))
    for envelope in (shell, boss):
        close(shape.common(envelope).Volume, 0)

    # Check the finished solid at both web faces, including the six windows.
    expected = [(0, 0, mm("BossHole"))]
    for count, pitch, diameter in [(3, "RotorPCD", "RotorHoleDiameter"),
                                   (6, "WindowPCD", "WindowDiameter")]:
        radius = mm(pitch) / 2
        for i in range(count):
            angle = 2 * math.pi * i / count
            expected.append((radius*math.cos(angle), radius*math.sin(angle), mm(diameter)))
    circles = [e.Curve for e in shape.Edges if isinstance(e.Curve, Part.Circle)]
    for x, y, dia in expected:
        for z in (inset, contact):
            assert any((c.Location - V(x, y, z)).Length < 1e-6 and
                       abs(c.Radius*2 - dia) < 1e-6 for c in circles), (x, y, z, dia)
    barrel = (outer**2 - inner**2) * width
    plate = (inner**2 - sum(d**2 for _, _, d in expected)) * web
    close(shape.Volume, math.pi * (barrel + plate) / 4)
    return shape


def main():
    out = Path(os.environ.get("WHEEL_OUTPUT", HERE)).resolve()
    out.mkdir(parents=True, exist_ok=True)
    names = ("wheel.FCStd", "wheel.step", "wheel.stl")
    for name in names:
        if (out / name).exists():
            raise FileExistsError(out / name)
    with TemporaryDirectory(dir=out) as work:
        native, step, stl = [Path(work) / name for name in names]
        doc = App.newDocument("RearWheel")
        body = build(doc)
        shape = verify(doc)
        if App.GuiUp:
            import FreeCADGui as Gui
            view = Gui.activeDocument().activeView()
            view.setCameraOrientation(App.Rotation(V(1, 0, 0), 156))
            view.fitAll()
        doc.saveAs(str(native))
        Part.export([body], str(step))
        step.write_bytes(re.sub(rb"[ \t]+(?=\r?\n)", b"", step.read_bytes()))
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.02,
                                      AngularDeflection=0.07, Relative=False)
        mesh.write(str(stl))
        volume = shape.Volume
        App.closeDocument(doc.Name)
        doc = App.openDocument(str(native))
        verify(doc)
        App.closeDocument(doc.Name)
        exchange = Part.read(str(step))
        assert exchange.isValid() and len(exchange.Solids) == 1
        assert abs(exchange.Volume - volume) < 1e-4
        mesh = Mesh.Mesh(str(stl))
        assert mesh.isSolid() and mesh.countComponents() == 1
        assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
        assert not mesh.hasNonUniformOrientedFacets()
        assert abs(mesh.Volume / volume - 1) < 0.001
        for name in names:
            os.link(Path(work) / name, out / name)
        print(f"Validated: {volume:.2f} mm^3, {mesh.CountFacets} triangles")


if __name__ == "__main__":
    main()
