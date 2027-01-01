"""FOC試験用振り子。FreeCAD 26.3 の Python コンソールで実行する。
import runpy
runpy.run_path('/absolute/path/generate_pendulum.py')["main"]()

原点はローター端面の軸中心、+Z が重り側。Dimensions の B 列で寸法を変更する。
モーターのボス寸法は RotorBossDiameter と RotorBossHeight、逃げは片側と軸方向で指定する。
重り穴の間隔は WeightPitch、穴径は WeightHoleDiameter で編集する。
再実行時は Pendulum.FCStd と Pendulum.stl を置換する。
"""
import FreeCAD as App

import math
from pathlib import Path
from tempfile import TemporaryDirectory

import Mesh
import MeshPart
import Part
import PartDesign
import Sketcher

V = App.Vector
Z = V(0, 0, 1)
C = Sketcher.Constraint
OUTPUT = Path(__file__).resolve().with_name("Pendulum.FCStd")


def dimensions(doc):
    sheet = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    rows = [
        ("ArmRadius", "150 mm", "モーター軸から中央の重り穴中心まで"),
        ("WeightPitch", "25 mm", "長手方向に並ぶ重り穴3個の中心間隔"),
        ("Thickness", "5.5 mm", "ローター取付面から重り側端面まで"),
        ("EndRadius", "12.5 mm", "軸・重り穴を中心とする外形円弧の半径"),
        ("EdgeRadius", "2.5 mm", "外周両面の丸み"),
        ("LipRadius", "0.5 mm", "M2 座ぐり入口と重り穴両面の丸み"),
        ("WeightHoleDiameter", "11 mm", "M10 ボルト通し穴径（背面ナット固定）"),
        ("WeightBoltLength", "15 mm", "M10 ボルトの首下長さ"),
        ("NutHeight", "8 mm", "M10 ナットの想定高さ（座金なし）"),
        ("NutWidth", "17 mm", "M10 ナットとボルト頭の想定二面幅"),
        ("RotorPCD", "12 mm", "rear_wheel の回転側 M2×3、120°等配"),
        ("RotorHoleDiameter", "2.3 mm", "M2 通し穴径"),
        ("SeatDiameter", "4.6 mm", "M2 頭部の座ぐり径"),
        ("RotorScrewLength", "6 mm", "回転側 M2 ねじの首下長さ"),
        ("WebThickness", "3.4 mm", "M2 座面からローターまでの締結厚"),
        ("RotorBossDiameter", "9 mm", "モーター回転側のボス外径"),
        ("RotorBossHeight", "1.8 mm", "モーター回転側のボス高さ"),
        ("BossRadialGap", "0.2 mm", "ボスと逃げ穴の片側の隙間"),
        ("BossAxialGap", "0.4 mm", "ボス先端と穴底の隙間"),
        ("RotorScrewPitch", "=RotorPCD * sqrt(3) / 2", "隣り合う M2 穴の中心間距離"),
        ("BossDiameter", "=RotorBossDiameter + 2 * BossRadialGap", "振り子側のボス逃げ穴径"),
        ("BossDepth", "=RotorBossHeight + BossAxialGap", "振り子側のボス逃げ深さ"),
        ("BossWall", "=(RotorPCD - RotorHoleDiameter - BossDiameter) / 2", "逃げ穴と M2 通し穴の間の最小肉厚"),
        ("SeatDepth", "=Thickness - WebThickness", "M2 頭部の座ぐり深さ"),
        ("RotorInsertion", "=RotorScrewLength - WebThickness", "回転側 M2 の挿入長（参照穴深さ 2.8 mm）"),
        ("NutSeatDiameter", "=2 * (EndRadius - EdgeRadius)", "背面のナット座面の外径"),
        ("BoltProjection", "=WeightBoltLength - Thickness - NutHeight", "ナットから出るねじ先の長さ"),
        ("WeightGap", "=WeightPitch - 2 * NutWidth / sqrt(3)", "隣の六角部と角同士が向き合うときの隙間"),
        ("InnerHoleRadius", "=ArmRadius - WeightPitch", "モーター軸から手前の重り穴中心まで"),
        ("OuterHoleRadius", "=ArmRadius + WeightPitch", "モーター軸から先端の重り穴中心まで"),
    ]
    for col, label, width in zip("ABC", ("パラメータ", "値", "説明"), (175, 115, 395)):
        sheet.set(col + "1", label)
        sheet.setColumnWidth(col, width)
    sheet.setBackground("A1:C1", (0.12, 0.26, 0.36))
    sheet.setForeground("A1:C1", (1.0, 1.0, 1.0))
    sheet.setStyle("A1:C1", "bold", "add")
    for i, (name, value, note) in enumerate(rows, 2):
        sheet.set(f"A{i}", name)
        sheet.set(f"B{i}", value)
        sheet.setAlias(f"B{i}", name)
        sheet.set(f"C{i}", note)
        if value.startswith("="):
            sheet.setBackground(f"B{i}", (0.86, 0.92, 0.96))
    doc.recompute()
    return sheet


def bind(sketch, constraint, expression):
    index = sketch.addConstraint(constraint)
    sketch.setExpression(f"Constraints[{index}]", expression)


def point(sheet, x, y):
    return V(sheet.evalExpression(x).Value if x else 0,
             sheet.evalExpression(y).Value if y else 0, 0)


def locate(sketch, i, x, y):
    for coord, axis, expr in (("X", -2, x), ("Y", -1, y)):
        if expr is None:
            sketch.addConstraint(C("PointOnObject", i, 3, axis))
        else:
            value = sketch.Document.Dimensions.evalExpression(expr).Value
            bind(sketch, C("Distance" + coord, i, 3, value), expr)


WEIGHTS = [("-Dimensions." + radius, None)
           for radius in ("InnerHoleRadius", "ArmRadius", "OuterHoleRadius")]
ROTOR = [("Dimensions.RotorPCD / 2", None)] + [
    ("-Dimensions.RotorPCD / 4", sign + "Dimensions.RotorScrewPitch / 2")
    for sign in ("-", "")]


def rounded_arm(body):
    # モーター軸と先端穴を中心とする半円を共通接線でつなぐ。
    sk = body.newObject("Sketcher::SketchObject", "ArmOutline")
    s = body.Document.Dimensions
    arcs = []
    for (x, y), start in [((None, None), -math.pi / 2), (WEIGHTS[-1], math.pi / 2)]:
        center = point(s, x, y)
        arc = Part.ArcOfCircle(Part.Circle(center, Z, s.EndRadius.Value), start, start + math.pi)
        arcs.append(arc)
        i = sk.addGeometry(arc, False)
        locate(sk, i, x, y)
        bind(sk, C("Radius", i, s.EndRadius.Value), "Dimensions.EndRadius")
    for i, arc in enumerate(arcs):
        j = 1 - i
        line = sk.addGeometry(Part.LineSegment(arc.EndPoint, arcs[j].StartPoint), False)
        sk.addConstraint(C("Tangent", i, 2, line, 1))
        sk.addConstraint(C("Tangent", line, 2, j, 1))
    pad = body.newObject("PartDesign::Pad", "Arm")
    pad.Profile = sk
    pad.setExpression("Length", "Dimensions.Thickness")
    pad.Refine = True
    body.Document.recompute()


def circles(body, name, centers, diameter, front=False):
    sk = body.newObject("Sketcher::SketchObject", name)
    if front:
        sk.setExpression("Placement.Base.z", "Dimensions.Thickness")
    s = body.Document.Dimensions
    size = getattr(s, diameter).Value
    for x, y in centers:
        center = point(s, x, y)
        i = sk.addGeometry(Part.Circle(center, Z, size / 2), False)
        locate(sk, i, x, y)
        bind(sk, C("Diameter", i, size), "Dimensions." + diameter)
    return sk


def pocket(body, name, centers, diameter, depth=None, front=False):
    sk = circles(body, name + "Sketch", centers, diameter, front)
    cut = body.newObject("PartDesign::Pocket", name)
    cut.Profile = sk
    cut.Reversed = not front
    if depth is None:
        cut.Type = "ThroughAll"
    else:
        cut.setExpression("Length", "Dimensions." + depth)
    body.Document.recompute()


def fillet(body, name, radius, select):
    base = body.Tip
    edges = [f"Edge{i}" for i, e in enumerate(base.Shape.Edges, 1) if select(e)]
    if not edges:
        raise ValueError(f"No edges for {name}")
    feature = body.newObject("PartDesign::Fillet", name)
    feature.Base = (base, edges)
    feature.setExpression("Radius", "Dimensions." + radius)
    body.Document.recompute()


def build(doc):
    s = dimensions(doc)
    body = doc.addObject("PartDesign::Body", "Pendulum")
    rounded_arm(body)
    fillet(body, "OuterRounds", "EdgeRadius", lambda e: e.BoundBox.ZLength < 1e-6)

    # 振り子は rear_wheel と同じ回転側の3穴に締結する。
    pocket(body, "BossRelief", [(None, None)], "BossDiameter", "BossDepth")
    pocket(body, "RotorBores", ROTOR, "RotorHoleDiameter")
    pocket(body, "HeadRecesses", ROTOR, "SeatDiameter", "SeatDepth", front=True)

    # 表からボルトを通し、背面の平面にナットを着座させる。
    pocket(body, "WeightBore", WEIGHTS, "WeightHoleDiameter")
    weight_centers = [point(s, x, y) for x, y in WEIGHTS]

    def opening(e):
        if not isinstance(e.Curve, Part.Circle) or not e.isClosed():
            return False
        center = e.Curve.Location
        return (abs(center.z - s.Thickness.Value) < 1e-5
                or any((center - p).Length < 1e-5 for p in weight_centers))

    fillet(body, "OpeningRounds", "LipRadius", opening)
    for item in body.Group:
        item.Visibility = item == body.Tip
    body.Visibility = True
    return body


def verify(doc):
    doc.recompute()
    for obj in doc.Objects:
        if "Invalid" in obj.State:
            raise ValueError(f"Invalid feature: {obj.Name}")
        if obj.TypeId == "Sketcher::SketchObject" and not obj.FullyConstrained:
            raise ValueError(f"Underconstrained sketch: {obj.Name}")
    shape = doc.Pendulum.Shape
    if not shape.isValid() or len(shape.Solids) != 1 or not shape.Shells[0].isClosed():
        raise ValueError("Expected one closed solid")
    shape.check(True)
    s = doc.Dimensions

    def check(value, expected):
        if abs(value - expected) > 1e-5:
            raise ValueError(f"Measured {value}, expected {expected}")

    bounds = shape.optimalBoundingBox(False)
    check(bounds.XLength, 2 * s.EndRadius.Value + s.OuterHoleRadius.Value)
    check(bounds.YLength, 2 * s.EndRadius.Value)
    check(bounds.ZLength, s.Thickness.Value)

    # 円筒の端を実形状で検査する。穴底・座面を含め、軸方向の位置も照合する。
    rings = [e.Curve for e in shape.Edges if e.isClosed() and isinstance(e.Curve, Part.Circle)]

    def ring(x, y, z, diameter):
        center = V(x, y, z)
        for c in rings:
            if (c.Location - center).Length < 1e-5 and abs(2 * c.Radius - diameter) < 1e-5:
                return c
        raise ValueError(f"Missing bore: {center}, diameter {diameter}")

    # 暫定モーターモデルとは独立に、仕様のボスを取付面から挿入して検査する。
    mouth = ring(0, 0, 0, s.BossDiameter.Value)
    floor = ring(0, 0, s.BossDepth.Value, s.BossDiameter.Value)
    boss = Part.makeCylinder(s.RotorBossDiameter.Value / 2, s.RotorBossHeight.Value)
    check(shape.common(boss).Volume, 0)
    check(mouth.Radius - s.RotorBossDiameter.Value / 2, s.BossRadialGap.Value)
    check(floor.Location.z - s.RotorBossHeight.Value, s.BossAxialGap.Value)
    if min(s.BossRadialGap.Value, s.BossAxialGap.Value, s.BossWall.Value) <= 0:
        raise ValueError("Check rotor boss clearance and separation from M2 holes")
    if not 0 < s.RotorInsertion.Value <= 2.8 or s.SeatDepth.Value < 2:
        raise ValueError("Check M2 insertion and head clearance against the reference rotor")
    centers = []
    for angle in (0, 120, 240):
        r = s.RotorPCD.Value / 2
        x, y = r * math.cos(math.radians(angle)), r * math.sin(math.radians(angle))
        bore = ring(x, y, 0, s.RotorHoleDiameter.Value)
        centers.append(bore.Location)
        check(bore.Location.Length - bore.Radius - mouth.Radius, s.BossWall.Value)
        ring(x, y, s.WebThickness.Value, s.RotorHoleDiameter.Value)
        ring(x, y, s.WebThickness.Value, s.SeatDiameter.Value)
        # 回転側は頭部を直径3.8 mm、高さ2 mmの円筒で検査する。
        base = V(x, y, s.WebThickness.Value)
        screw = Part.makeCylinder(1, s.RotorScrewLength.Value, base, -Z)
        head = Part.makeCylinder(1.9, 2, base)
        check(shape.common(screw).Volume + shape.common(head).Volume, 0)
    for i, center in enumerate(centers):
        check((center - centers[i - 1]).Length, s.RotorScrewPitch.Value)
    check(doc.WeightBoreSketch.GeometryCount, 3)
    middle, pitch = s.ArmRadius.Value, s.WeightPitch.Value
    diameter, lip = s.WeightHoleDiameter.Value, s.LipRadius.Value
    check(s.InnerHoleRadius.Value, middle - pitch)
    check(s.OuterHoleRadius.Value, middle + pitch)
    # 六角部の向きに依存しない隙間と、座金なしでナットを通り切る長さを確認する。
    seat_radius = s.NutWidth.Value / math.sqrt(3)
    if s.WeightGap.Value <= 0:
        raise ValueError("Insufficient clearance between adjacent nuts")
    if s.BoltProjection.Value < 0:
        raise ValueError("M10 bolt does not reach the back of the nut")
    for radius in (middle - pitch, middle, middle + pitch):
        x = -radius
        for z in (lip, s.Thickness.Value - lip):
            ring(x, 0, z, diameter)
        for z in (0, s.Thickness.Value):
            ring(x, 0, z, diameter + 2 * lip)
        bolt = Part.makeCylinder(5, s.WeightBoltLength.Value, V(x, 0, s.Thickness.Value), -Z)
        check(shape.common(bolt).Volume, 0)
        seat = Part.Face(Part.Wire([Part.makeCircle(seat_radius, V(x, 0, 0))]))
        check(seat.common(shape).Area, math.pi * (seat_radius**2 - (diameter / 2 + lip)**2))
    return shape.Volume


def export_stl(shape, path):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.015,
                                  AngularDeflection=0.08, Relative=False)
    mesh.write(str(path))
    saved = Mesh.Mesh(str(path))
    if not saved.isSolid() or saved.countComponents() != 1:
        raise ValueError("Expected one closed STL mesh")
    if abs(saved.Volume / shape.Volume - 1) > 0.001:
        raise ValueError("STL volume differs from the solid")
    bounds = shape.optimalBoundingBox(False)
    for axis in ("XLength", "YLength", "ZLength"):
        if abs(getattr(saved.BoundBox, axis) - getattr(bounds, axis)) > 0.03:
            raise ValueError(f"STL dimension mismatch: {axis}")


def main():
    with TemporaryDirectory(dir=OUTPUT.parent) as folder:
        path = Path(folder) / OUTPUT.name
        stl = path.with_suffix(".stl")
        doc = App.newDocument("Pendulum")
        try:
            body = build(doc)
            volume = verify(doc)
            if App.GuiUp:
                import FreeCADGui as Gui
                for item in (body, body.Tip):
                    item.ViewObject.ShapeColor = (0.43, 0.66, 0.79)
                    item.ViewObject.Deviation = 0.12
                view = Gui.activeDocument().activeView()
                view.setCameraOrientation(App.Rotation(Z, -32).multiply(
                    App.Rotation(V(1, 0, 0), 29)))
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
            export_stl(doc.Pendulum.Shape, stl)
        finally:
            App.closeDocument(doc.Name)
        path.replace(OUTPUT)
        stl.replace(OUTPUT.with_suffix(".stl"))
    print(f"Validated {OUTPUT.name} and {stl.name}: {volume:.3f} mm^3")


if __name__ == "__main__":
    main()
