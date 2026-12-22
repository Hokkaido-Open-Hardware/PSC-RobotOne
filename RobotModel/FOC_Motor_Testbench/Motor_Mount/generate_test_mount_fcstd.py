"""FOCモーター試験治具（L字型、mm）。FreeCAD 26.3 の Python コンソールで実行。
import runpy
runpy.run_path('/absolute/path/generate_test_mount_fcstd.py', run_name='__main__')

Dimensions の B 列で寸法を変更する。原点は机の手前の縁の中央。
XY が机上面、XZ が取付面、モーターは -Y 側。印刷面は Z=0。
再実行するとスクリプトと同じフォルダの TestMount.FCStd を置き換える。
"""
import FreeCAD as App

import math
import re
from pathlib import Path
from tempfile import TemporaryDirectory

import Part
import PartDesign
import Sketcher

V = App.Vector
C = Sketcher.Constraint
OUTPUT = Path(__file__).resolve().with_name("TestMount.FCStd")
XZ = App.Rotation(V(1, 0, 0), 90)
YZ = App.Rotation(V(1, 1, 1), 120)


def dimensions(doc):
    sheet = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    rows = [
        ("PitchX", 20, "ボルト穴の左右ピッチ"),
        ("PitchZ", 20, "ボルト穴の上下ピッチ"),
        ("BoreDiameter", 3.4, "M3 貫通穴径"),
        ("AxisX", 0, "軸中心の左右位置（右が正）"),
        ("AxisHeight", 34, "机上面から軸中心までの高さ"),
        ("PlateWidth", 40, "左右それぞれの万力固定面の幅"),
        ("PlateThickness", 3, "左右の固定プレートの厚さ"),
        ("BaseDepth", 40, "ベース奥行き"),
        ("BaseThickness", 6, "中央部のベース厚さ"),
        ("Transition", 8, "中央部から固定面までの傾斜幅"),
        ("BaseRadius", 3, "ベース外側四隅の半径"),
        ("FaceWidth", 48, "モーター取付面の幅"),
        ("FaceThickness", 6, "モーター取付面の厚さ"),
        ("TopMargin", 28, "軸中心から取付面上端まで"),
        ("TopRadius", 10, "取付面の上隅の半径"),
        ("RibWidth", 5, "左右リブの厚さ"),
        ("RibDepth", 30, "取付面背面からのリブ奥行き"),
        ("RibHeight", 28, "ベース上面からのリブ高さ"),
        ("SlotWidth", 12, "軸端・配線用の開口幅"),
        ("SlotHeight", 36, "開口の直線部高さ（上部に45°の山形を追加）"),
    ]
    for col, title, width in zip("ABC", ("パラメータ", "編集値", "寸法の説明（mm）"), (165, 100, 355)):
        sheet.set(col + "1", title)
        sheet.setColumnWidth(col, width)
    sheet.setBackground("A1:C1", (0.12, 0.26, 0.36))
    sheet.setForeground("A1:C1", (1.0, 1.0, 1.0))
    sheet.setStyle("A1:C1", "bold", "add")
    for i, (name, value, note) in enumerate(rows, 2):
        sheet.set(f"A{i}", name)
        sheet.set(f"B{i}", f"{value} mm")
        sheet.setAlias(f"B{i}", name)
        sheet.set(f"C{i}", note)
    doc.recompute()
    return sheet


def expression(text):
    return re.sub(r"[A-Za-z]+", lambda m: "Dimensions." + m[0], text)


def constrain(sketch, constraint, text):
    index = sketch.addConstraint(constraint)
    sketch.setExpression(f"Constraints[{index}]", expression(text))


def polygon(body, name, rotation, coordinates):
    """原点基準の閉輪郭。水平・垂直辺は同一寸法を二重に拘束しない。"""
    sketch = body.newObject("Sketcher::SketchObject", name)
    sketch.Placement = App.Placement(V(), rotation)
    sheet = body.Document.Dimensions

    def mm(text):
        return sheet.evalExpression(text).Value if text else 0.0

    points = [V(mm(x), mm(y), 0) for x, y in coordinates]
    count = len(points)
    for i, a in enumerate(points):
        sketch.addGeometry(Part.LineSegment(a, points[(i + 1) % count]), False)
    for i, (x, y) in enumerate(coordinates):
        prev = (i - 1) % count
        sketch.addConstraint(C("Coincident", prev, 2, i, 1))
        if x == coordinates[prev][0]:
            sketch.addConstraint(C("Vertical", prev))
        elif x is None:
            sketch.addConstraint(C("PointOnObject", i, 1, -2))
        else:
            constrain(sketch, C("DistanceX", i, 1, mm(x)), x)
        if y == coordinates[prev][1]:
            sketch.addConstraint(C("Horizontal", prev))
        elif y is None:
            sketch.addConstraint(C("PointOnObject", i, 1, -1))
        else:
            constrain(sketch, C("DistanceY", i, 1, mm(y)), y)
    return sketch


def extrude(sketch, name, length=None, reverse=False):
    body = sketch.getParentGeoFeatureGroup()
    kind = "Pad" if length else "Pocket"
    feature = body.newObject("PartDesign::" + kind, name)
    feature.Profile = sketch
    feature.Reversed = reverse
    if length:
        feature.setExpression("Length", expression(length))
    else:
        feature.Type = "ThroughAll"
    feature.Refine = True
    body.Document.recompute()
    return feature


def fillet(body, base, name, radius, select):
    edges = [f"Edge{i}" for i, edge in enumerate(base.Shape.Edges, 1) if select(edge.BoundBox)]
    if not edges:
        raise ValueError(f"No edges for {name}")
    feature = body.newObject("PartDesign::Fillet", name)
    feature.Base = (base, edges)
    feature.setExpression("Radius", expression(radius))
    body.Document.recompute()


def build(doc):
    s = dimensions(doc)
    body = doc.addObject("PartDesign::Body", "TestMount")
    # 机上の左右の当て面を水平に保ち、中央の厚い部分と斜面でつなぐ。
    half = "FaceWidth / 2"
    land = half + " + Transition"
    outer = land + " + PlateWidth"
    base = polygon(body, "BaseSection", XZ, [
        (f"-({outer})", None), (outer, None), (outer, "PlateThickness"),
        (land, "PlateThickness"), (half, "BaseThickness"), ("-" + half, "BaseThickness"),
        (f"-({land})", "PlateThickness"), (f"-({outer})", "PlateThickness")])
    foot = extrude(base, "DeskBase", "BaseDepth", reverse=True)
    fillet(body, foot, "PlateCorners", "BaseRadius",
           lambda b: b.ZLength > 0 and b.XLength < 1e-6 and b.YLength < 1e-6)

    top = "AxisHeight + TopMargin"
    wall = polygon(body, "UprightOutline", XZ, [
        ("-" + half, "BaseThickness"), (half, "BaseThickness"), (half, top), ("-" + half, top)])
    upright = extrude(wall, "MotorFace", "FaceThickness", reverse=True)
    fillet(body, upright, "TopCorners", "TopRadius",
           lambda b: b.YLength > 0 and b.ZMin > s.evalExpression(top).Value - 1e-5)

    for side, position in [("Left", "-" + half), ("Right", half + " - RibWidth")]:
        rib = polygon(body, side + "Gusset", YZ, [
            ("FaceThickness", "BaseThickness"), ("FaceThickness + RibDepth", "BaseThickness"),
            ("FaceThickness", "BaseThickness + RibHeight")])
        rib.setExpression("Placement.Base.x", expression(position))
        extrude(rib, side + "Rib", "RibWidth")

    # 上部は両側から45度で閉じる。モーター軸の移動に配線口と4穴が追従する。
    left, right = "AxisX - SlotWidth / 2", "AxisX + SlotWidth / 2"
    low, high = "AxisHeight - SlotHeight / 2", "AxisHeight + SlotHeight / 2"
    slot = polygon(body, "CableOutline", XZ, [
        (left, low), (right, low), (right, high), ("AxisX", high + " + SlotWidth / 2"),
        (left, high)])
    extrude(slot, "ShaftAndCableOpening")

    holes = body.newObject("Sketcher::SketchObject", "BoltPattern")
    holes.Placement = App.Placement(V(), XZ)
    for sx in ("-", "+"):
        for sz in ("-", "+"):
            x = f"AxisX {sx} PitchX / 2"
            z = f"AxisHeight {sz} PitchZ / 2"
            p = V(s.evalExpression(x).Value, s.evalExpression(z).Value, 0)
            i = holes.addGeometry(Part.Circle(p, V(0, 0, 1), s.BoreDiameter.Value / 2), False)
            constrain(holes, C("DistanceX", i, 3, p.x), x)
            constrain(holes, C("DistanceY", i, 3, p.y), z)
            constrain(holes, C("Diameter", i, s.BoreDiameter.Value), "BoreDiameter")
    tip = extrude(holes, "MotorBoltHoles")
    for feature in body.Group:
        feature.Visibility = feature == tip
    body.Visibility = True
    return body


def verify(doc):
    doc.recompute()
    for obj in doc.Objects:
        if "Invalid" in obj.State:
            raise ValueError(f"Invalid feature: {obj.Name}")
        if obj.TypeId == "Sketcher::SketchObject" and not obj.FullyConstrained:
            raise ValueError(f"Underconstrained sketch: {obj.Name}")
    shape = doc.TestMount.Shape
    if not shape.isValid() or len(shape.Solids) != 1 or not shape.Shells[0].isClosed():
        raise ValueError("Expected one closed solid")
    shape.check(True)
    s = doc.Dimensions

    def check(actual, target):
        if not math.isclose(actual, target, abs_tol=1e-5):
            raise ValueError(f"Measured {actual}, expected {target}")

    bounds = shape.optimalBoundingBox(False)
    check(bounds.XLength, s.FaceWidth.Value + 2 * (s.Transition.Value + s.PlateWidth.Value))
    check(bounds.YLength, s.BaseDepth.Value)
    check(bounds.ZMin, 0)
    check(bounds.ZMax, s.AxisHeight.Value + s.TopMargin.Value)
    # 実形状の底面、正面および左右の水平面を測定する。
    bottom = min(shape.Faces, key=lambda f: f.CenterOfMass.z)
    front = min(shape.Faces, key=lambda f: f.CenterOfMass.y)
    check(bottom.BoundBox.ZLength, 0)
    check(front.BoundBox.YLength, 0)
    check(bottom.normalAt(0, 0).dot(front.normalAt(0, 0)), 0)
    for side in (-1, 1):
        pad = max((f for f in shape.Faces if f.BoundBox.ZLength < 1e-6),
                  key=lambda f: side * f.CenterOfMass.x)
        check(pad.BoundBox.XLength, s.PlateWidth.Value)
        check(pad.BoundBox.YLength, s.BaseDepth.Value)
        check(pad.BoundBox.ZMax, s.PlateThickness.Value)

    x, z = s.AxisX.Value, s.AxisHeight.Value
    depth, thickness = s.BaseDepth.Value, s.FaceThickness.Value
    # 貫通穴の円筒面、ボルト頭・工具用の背面通路（直径8）、基板外径と配線経路。
    bores = [f for f in shape.Faces if isinstance(f.Surface, Part.Cylinder)
             and abs(f.Surface.Axis.y) > 0.99999
             and abs(f.ParameterRange[1] - f.ParameterRange[0] - 2 * math.pi) < 1e-6]
    if len(bores) != 4:
        raise ValueError("Expected four cylindrical bores")
    direction = V(0, 1, 0)
    for dx in (-0.5, 0.5):
        for dz in (-0.5, 0.5):
            cx = x + dx * s.PitchX.Value
            cz = z + dz * s.PitchZ.Value
            center = V(cx, thickness / 2, cz)
            bore = min(bores, key=lambda f: (f.CenterOfMass - center).Length)
            check((bore.CenterOfMass - center).Length, 0)
            check(bore.Surface.Radius * 2, s.BoreDiameter.Value)
            check(bore.BoundBox.YLength, thickness)
            tool = Part.makeCylinder(4, depth, V(cx, thickness, cz), direction)
            check(shape.common(tool).Volume, 0)
    board = Part.makeCylinder(16, 7.7, V(x, thickness, z), direction)
    w, h = s.SlotWidth.Value, s.SlotHeight.Value
    passage = Part.makeBox(w, depth, h, V(x - w / 2, 0, z - h / 2))
    check(shape.common(board).Volume, 0)
    check(shape.common(passage).Volume, 0)
    return shape.Volume


def main():
    with TemporaryDirectory(dir=OUTPUT.parent) as folder:
        path = Path(folder) / OUTPUT.name
        doc = App.newDocument("TestMount")
        try:
            body = build(doc)
            volume = verify(doc)
            if App.GuiUp:
                import FreeCADGui as Gui
                body.Tip.ViewObject.ShapeColor = (0.43, 0.66, 0.79)
                body.Tip.ViewObject.Deviation = 0.12
                view = Gui.activeDocument().activeView()
                view.setCameraOrientation(App.Rotation(V(0, 0, 1), 28).multiply(
                    App.Rotation(V(1, 0, 0), 66)))
                view.fitAll()
            doc.saveAs(str(path))
        finally:
            App.closeDocument(doc.Name)
        doc = App.openDocument(str(path))
        try:
            for obj in doc.Objects:
                if obj.TypeId == "Sketcher::SketchObject":
                    obj.touch()
            if abs(verify(doc) - volume) > 1e-5:
                raise ValueError("Volume changed after reloading")
        finally:
            App.closeDocument(doc.Name)
        path.replace(OUTPUT)
    print(f"Validated {OUTPUT.name}: {volume:.3f} mm^3")


if __name__ == "__main__":
    main()
