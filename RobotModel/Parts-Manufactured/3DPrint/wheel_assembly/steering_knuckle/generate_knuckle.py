"""FreeCAD 26.3 GUI: runpy.run_path(path)["main"](). Lengths in mm."""
import re
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import FreeCAD as App
import FreeCADGui as Gui
import InvoluteGearFeature
import JointObject
import Mesh
import MeshPart
import Part

V = App.Vector
HERE = Path(__file__).resolve().parent
COVER = "Steering_Cover"
ARM, SERVO, SMALL, LARGE, ASM = (
    "Steering_Knuckle", "SG90", "Steering_Pinion", "Steering_Gear", "Assembly"
)
# The whole module is referenced to the vertical kingpin. The arm lies at -Y.
MOTION = [
    ("Steer", "0 deg", "操舵角（目標 ±40°）"),
    ("Roll", "0 deg", "車輪回転角"),
]
SUPPORT = [
    ("ArmHeight", 80, "支持部全高"),
    ("TrayHeight", 18, "ギア収納部高さ"),
    ("ArmWidth", 50, "外装幅"),
    ("ArmDepth", 16, "縦柱の厚さ"),
    ("TireTopGap", 5, "タイヤ上端とトレー下面の隙間"),
    ("MountPitchMin", 19, "M3 長穴の最小ピッチ"),
    ("MountPitchMax", 23, "M3 長穴の最大ピッチ"),
    ("MountBore", 3.2, "M3 通し径"),
    ("AxleBore", 10, "モーター軸逃げ径"),
    ("MotorWeb", 6, "モーター締結部残厚"),
    ("ServoGap", .4, "サーボ片側の隙間"),
    ("LeadRelief", .45, "配線を通すための X 方向追加逃げ（各端）"),
    ("Pilot", 1.6, "フランジねじ下穴径"),
    ("BearingSeat", 8.1, "軸受座径"),
    ("RimWall", 2.4, "トレー周壁"),
    ("FloorGap", .7, "歯車下面とトレー床の隙間"),
    ("CoverPitch", 38, "カバーねじ間隔"),
    ("HubGap", .8, "固定ボスとカバーの半径隙間"),
    ("RibDepth", 3, "側面のリブ間の掘り込み深さ"),
    ("LidThickness", 1.6, "着脱カバー厚さ"),
    ("WheelWidth", 27, "タイヤ幅"),
    ("TireDiameter", 66, "タイヤ径"),
]
TRUSS = [
    ("TrussDepth", 1.8, "両面のモーター周辺の掘り込み深さ"),
    ("TrussTopDepth", .3, "両面のサーボ収納部の掘り込み深さ"),
]
CABLE = [
    ("LeadX", 15.5, "上面配線口の中心 X"),
    ("LeadWidth", 6, "上面配線口の幅 X"),
    ("LeadDepth", 9.5, "上面配線口の奥行 Y"),
]
DRIVE = [
    ("MountPitch", 20, "2208-80T 固定ねじピッチ"),
    ("MotorThickness", 25, "2208-80T 取付面間（ボスを除く）"),
    ("RotorFaceY", "=MotorY + MotorThickness", "ホイール取付面"),
]
CASE = [
    ("BodyWidth", 23, "サーボ本体幅"),
    ("BodyDepth", 12.6, "奥行"),
    ("BodyHeight", 22.5, "ケース高さ"),
    ("CollarTop", 26.7, "軸肩高さ"),
    ("ShaftTop", 29.2, "全高"),
    ("EndOffset", 6.3, "右端から軸心まで"),
    ("EarWidth", 32.4, "フランジ幅"),
    ("EarLevel", 15.8, "フランジ下面高さ"),
    ("EarThick", 2.4, "フランジ厚さ"),
    ("EarPitch", 27.8, "取付穴ピッチ"),
    ("EarBore", 2.1, "フランジ穴径"),
]
PAIR = [
    ("Module", 1, "モジュール"),
    ("PressureAngle", "20 deg", "圧力角"),
    ("PinionTeeth", "18", "小歯車歯数"),
    ("GearTeeth", "38", "固定歯車歯数"),
    ("FaceWidth", 8, "歯幅"),
    ("Backlash", .20, "円周バックラッシ合計"),
    ("PinionRadius", "=Module * PinionTeeth / 2", "小歯車基準円半径"),
    ("GearRadius", "=Module * GearTeeth / 2", "大歯車基準円半径"),
    ("Spacing", "=GearRadius + PinionRadius", "軸間距離"),
    ("Ratio", "=GearTeeth / PinionTeeth", "サーボ角 / 操舵角"),
]
SPLINE_TEETH = 21
SPLINE = [
    ("ShaftDia", 4.6, "出力軸の山径"),
    ("RootDia", 4.1, "出力軸の谷径（仮定）"),
]
PINION = [
    ("SplineGap", .06, "セレーションの半径方向の逃げ"),
    ("SocketDia", "=ShaftDia+2*SplineGap", "穴の大径"),
    ("SocketMinor", "=RootDia+2*SplineGap", "穴の小径"),
    ("SocketDepth", 2.3, "軸の差込深さ"),
    ("CapBore", 2.2, "軸端ねじ通し径"),
]
GEAR = [
    ("SleeveBore", 6.4, "金属カラー通し径"),
    ("HubHeight", 3.8, "車体取付ボス突出量"),
    ("FixPitch", 16, "固定ねじピッチ"),
]
LAYOUT = [
    ("FloorZ", "=ArmHeight - TrayHeight", "トレー下面"),
    ("DeckZ", "=FloorZ + 7 mm", "トレー床上面"),
    ("GearZ", "=DeckZ + FloorGap", "歯車下面"),
    ("MotorY", "=-Spacing + ArmDepth / 2", "モーター取付面"),
    ("ServoX", "=EndOffset - BodyWidth / 2", "サーボ中心 X"),
    ("ServoZ", "=GearZ - CollarTop - 0.2 mm", "サーボ底面"),
    ("SeatZ", "=ServoZ + EarLevel", "フランジ座面"),
    ("SideGap", "=-MotorY - WheelWidth / 2", "タイヤ側面の隙間"),
    ("AxleHeight", "=FloorZ - TireTopGap - TireDiameter / 2", "下端から車軸まで"),
]
STEEL, DARK, GRAPHITE = "b9c5d0", "303846", "485364"
BRASS, ORANGE, BLUE = "cc9150", "f49a28", "2362ac"


class Model:
    def __init__(self, title, values):
        self.doc = self.parent = App.newDocument(title)
        self.assembly = title == ASM
        groups = {ARM: [SUPPORT, CASE, PAIR, LAYOUT, CABLE, TRUSS], SERVO: [CASE, SPLINE], COVER: [SUPPORT, PAIR, CABLE],
                  SMALL: [PAIR, SPLINE, PINION], LARGE: [PAIR, GEAR],
                  ASM: [MOTION, SUPPORT, CASE, PAIR, SPLINE, PINION, GEAR, LAYOUT, CABLE, DRIVE, TRUSS]}
        sheet = self.doc.addObject("Spreadsheet::Sheet", "Dimensions")
        for col, label, width in zip("ABC", ["Parameter", "Value", "説明"], [150, 120, 260]):
            sheet.set(col + "1", label)
            sheet.setColumnWidth(col, width)
        self.names = {}
        for group in groups[title]:
            for name, value, desc in group:
                row = str(len(self.names) + 2)
                self.names[name] = "Dimensions." + name
                if not isinstance(value, str):
                    value = f"{value} mm"
                if not value.startswith("="):
                    sheet.setBackground("B" + row, (.81, .93, 1.))
                    value = values.get(name, value)
                sheet.set("A" + row, name)
                sheet.set("B" + row, value)
                sheet.setAlias("B" + row, name)
                sheet.set("C" + row, desc)
        self.doc.recompute()

    def expr(self, obj, key, formula):
        if isinstance(formula, str):
            formula = re.sub(r"\b\w+\b", lambda m: self.names.get(m[0], m[0]), formula)
            obj.setExpression(key, formula)
        else:
            setattr(obj, key, formula)

    def new(self, kind, name):
        create = self.doc.addObject if self.parent == self.doc else self.parent.newObject
        obj = create("Part::" + kind, name)
        obj.Visibility = False
        return obj

    def locate(self, obj, x, y, z, along_y=False):
        obj.Placement = App.Placement(V(), App.Rotation(V(1, 0, 0), -90 if along_y else 0))
        for axis, v in zip("xyz", (x, y, z)):
            self.expr(obj, "Placement.Base." + axis, v if isinstance(v, str) else f"{v} mm")
        return obj

    def box(self, name, x, y, z, dx, dy, dz):
        obj = self.new("Box", name)
        for prop, value in zip(("Length", "Width", "Height"), (dx, dy, dz)):
            self.expr(obj, prop, value)
        return self.locate(obj, x, y, z)

    def cyl(self, name, r, h, z, x=0, y=0, along_y=False):
        obj = self.new("Cylinder", name)
        self.expr(obj, "Radius", r)
        self.expr(obj, "Height", h)
        return self.locate(obj, x, y, z, along_y)

    def op(self, kind, name, base, *tools):
        for tool in tools:
            obj = self.new(kind, name)
            obj.Base, obj.Tool, obj.Refine = base, tool, True
            base = obj
        return base

    def cut(self, name, base, *tools):
        return self.op("Cut", name, base, *tools)

    def join(self, name, base, *tools):
        return self.op("Fuse", name, base, *tools)

    def fillet(self, name, base, radius, numbers=(1, 3, 5, 7)):
        obj = self.new("Fillet", name)
        obj.Base = base
        obj.Edges = [(n, radius, radius) for n in numbers]
        return obj

    def finish(self, obj, label, color):
        obj.Label = label
        obj.Visibility = True
        v = obj.ViewObject
        v.DisplayMode = "Shaded"
        v.ShapeColor = tuple(n / 255 for n in bytes.fromhex(color))
        v.LineColor = tuple(n * .32 for n in v.ShapeColor)
        v.LineWidth, v.Deviation, v.AngularDeflection = 1., .12, 5.
        return obj


def round_edges(m, base, name, radius, select):
    m.doc.recompute()
    edges = [i for i, e in enumerate(base.Shape.Edges, 1) if select(e.CenterOfMass, e)]
    assert edges, name
    return m.fillet(name, base, radius, edges)


def housing(m, bottom, height):
    # Circular nose, servo flange shoulders and a smaller pinion lobe.
    nose = m.cyl("Crown", "ArmWidth/2", height, bottom)
    tail = m.cyl("Tail", 13, height, bottom, 0, "-Spacing")
    bridge = m.box("Bridge", "-ArmWidth/2", "-Spacing-10.5 mm", bottom,
                   "ArmWidth", "Spacing-2 mm", height)
    bridge = m.fillet("ShoulderRounds", bridge, 7.)
    shell = m.join("Envelope", nose, bridge, tail)
    return round_edges(m, shell, "Waist", 5.,
                       lambda p, e: e.BoundBox.ZLength > 1 and
                       (p.y < -37 and abs(p.x) < 12 or -18 < p.y < -5 and abs(p.x) > 15))


def lid_screws(m, stock, lid):
    for x in ("-CoverPitch/2", "CoverPitch/2"):
        y = "-Spacing+10 mm"
        if lid:
            hole = m.cyl("CoverBore", 1.15, "LidThickness+2 mm",
                         "ArmHeight-LidThickness-1 mm", x, y)
            if m.assembly:
                head = m.cyl("LidHead", 1.9, 1.5, "ArmHeight", x, y)
                shaft = m.cyl("LidShaft", .8, 8, "ArmHeight-8 mm", x, y)
                screw = m.join("LidScrew", head, shaft)
                m.finish(screw, "M2 cover screw", STEEL)
        else:
            hole = m.cyl("CoverPilot", "Pilot/2", 9, "ArmHeight-LidThickness-8 mm", x, y)
        stock = m.cut("CoverFixing", stock, hole)
    return stock


def chambers(m, name, main_radius, tail_radius, bottom, height):
    main = m.cyl(name+"Crown", main_radius, height, bottom)
    pinion = m.cyl(name+"Tail", tail_radius, height, bottom, 0, "-Spacing")
    bay = m.join(name+"Union", main, pinion)
    return round_edges(m, bay, name+"Throat", 5.,
                       lambda p, e: e.BoundBox.ZLength > 1 and p.y < -1)


def lead_passage(m, stock, bottom):
    duct = m.box("LeadDuct", "LeadX-LeadWidth/2", "-Spacing-LeadDepth/2", bottom,
                 "LeadWidth", "LeadDepth", "ArmHeight")
    return m.cut("LeadPassage", stock, m.fillet("DuctCorners", duct, 1.5))


def cover(m):
    lid = housing(m, "ArmHeight-LidThickness", "LidThickness")
    lid = round_edges(m, lid, "RolledEdge", .7,
                      lambda p, e: abs(p.z-m.doc.Dimensions.ArmHeight.Value) < .001 and p.y > 1)
    # A double-lobed groove follows the pitch axes. Keep the underside flat.
    outer = chambers(m, "Reveal", "ArmWidth/2-2 mm", 11.5, "ArmHeight-0.4 mm", 2)
    inner = chambers(m, "Island", "ArmWidth/2-3 mm", 10.5, "ArmHeight-1 mm", 3)
    lid = m.cut("RevealGroove", lid, m.cut("Border", outer, inner))
    lid = m.cut("BossClearance", lid,
                m.cyl("BossOpening", "12 mm+HubGap", "LidThickness+2 mm",
                      "ArmHeight-LidThickness-1 mm"),
                m.cyl("DriverOpening", 2.7, "LidThickness+2 mm",
                      "ArmHeight-LidThickness-1 mm", 0, "-Spacing"))
    rim = m.cut("Bezel", m.cyl("BezelOuter", 7.5, 2, "ArmHeight-0.4 mm", 0, "-Spacing"),
                m.cyl("BezelInner", 6.5, 3, "ArmHeight-1 mm", 0, "-Spacing"))
    lid = lid_screws(m, m.cut("PinionBezel", lid, rim), True)
    lid = lead_passage(m, lid, "ArmHeight-LidThickness-1 mm")
    if not m.assembly:
        m.locate(lid, 0, 0, "LidThickness-ArmHeight")
    return m.finish(lid, COVER, DARK)


def side_ribs(m, stock):
    # Alternating shallow triangular pockets leave diagonal webs on the post.
    for left in (True, False):
        x = "-ArmWidth/2-0.4 mm" if left else "ArmWidth/2-0.6 mm-RibDepth"
        for i in range(5 if left else 3):
            tool = m.new("Prism", "Relief")
            tool.Polygon, tool.Circumradius = 3, 5.8
            m.expr(tool, "Height", "RibDepth+1 mm")
            sign = 1 if i % 2 else -1
            # Keep the pockets on the post, clear of the servo flange and lead duct.
            m.locate(tool, x, f"-Spacing-({sign} mm)", 18+8*i)
            tool.Placement = App.Placement(
                V(), App.Rotation(V(0, sign, 0), V(0, 0, sign), V(1, 0, 0), "ZXY"))
            rounded = m.fillet("RibRoots", tool, .95, (1, 2, 5))
            stock = m.cut("Webbing", stock, rounded)
    return stock


def face_truss(m, stock, tire_side):
    # Rounded triangular recesses leave the diagonal ribs flush with the post.
    cutters = []

    def pocket(points, depth="TrussDepth"):
        profile = m.new("Polygon", "TrussProfile")
        profile.Close = True
        profile.Nodes = [V(x, 0, z) for x, z in points]
        y = "MotorY-"+depth if tire_side else "MotorY-ArmDepth-1 mm"
        m.locate(profile, 0, y, 0)
        tool = m.new("Extrusion", "TrussPocket")
        tool.Base, tool.Dir, tool.Solid = profile, V(0, 1, 0), True
        m.expr(tool, "LengthFwd", depth+"+1 mm")
        cutters.append(m.fillet("TrussRounds", tool, 1.1, (1, 2, 5)))

    if tire_side:
        # Wrap the diagonals around the motor flange, following the rounded heel.
        pocket([(-6, 3.6), (6, 3.6), (0, 8.6)])
        flank = [
            [(2.9, 8.5), (9.4, 3.6), (14.2, 11.5)],
            [(11.9, 4.4), (18.6, 7.6), (21.1, 17.8)],
            [(13.6, 13.3), (20.5, 18.8), (15.9, 23)],
            [(21, 21), (21, 28), (17, 24.5)],
            [(13.4, 34.2), (20.5, 30.2), (15.7, 26)],
            [(8.8, 38.1), (21, 33), (21, 38.1)],
        ]
        for s in (-1, 1):
            for triangle in flank:
                pocket([(s*x, z) for x, z in triangle])
    else:
        # Leave a solid band across the rear for the axle and counterbores.
        pocket([(-8, 3.6), (8, 3.6), (0, 17.2)])
        for s in (-1, 1):
            pocket([(s*1.4, 17.2), (s*17.4, 17.2), (s*9.4, 3.6)])
            pocket([(s*20.2, 17.2), (s*18.6, 5.8), (s*12.2, 3.6)])
        for i in range(-2, 3):
            x = i*7.6
            base, tip = (30.6, 38) if i % 2 == 0 else (38, 30.6)
            pocket([(x-5.8, base), (x+5.8, base), (x, tip)])

    # Both servo walls are 1.3 mm thick. Stop short of the inside elbow.
    top = 53.5 if tire_side else 58.5
    pocket([(-8.2, top), (8.2, top), (0, 40.5)], "TrussTopDepth")
    for s in (-1, 1):
        pocket([(s*1.4, 40.5), (s*17.8, 40.5), (s*9.6, top)], "TrussTopDepth")
        pocket([(s*20.6, 40.5), (s*20.6, top), (s*12.4, top)], "TrussTopDepth")

    pattern = m.new("Compound", "TrussPattern")
    pattern.Links = cutters
    if tire_side:
        # Preserve the flat seat even when the axle height changes.
        seat = m.cyl("MotorSeat", 15.5, "ArmDepth+2 mm", "AxleHeight",
                     0, "MotorY-ArmDepth-1 mm", True)
        pattern = m.cut("SeatClearance", pattern, seat)
        return m.cut("TireSideTruss", stock, pattern)
    return m.cut("RearTruss", stock, pattern)


def motor_slot(m, name, sign, diameter, depth):
    # Sweep each round end by half the difference in bolt pitches.
    y = "MotorY-ArmDepth-1 mm"
    left = "-MountPitchMax/2" if sign < 0 else "MountPitchMin/2"
    right = "-MountPitchMin/2" if sign < 0 else "MountPitchMax/2"
    bridge = m.box(name+"Web", left, y, "AxleHeight-("+diameter+")/2",
                   "(MountPitchMax-MountPitchMin)/2", depth, diameter)
    ends = [m.cyl(name+"End", diameter+"/2", depth, "AxleHeight", x, y, True)
            for x in (left, right)]
    return m.join(name, bridge, *ends)


def knuckle(m):
    post = m.box("Post", "-ArmWidth/2+0.6 mm", "MotorY-ArmDepth", 0,
                 "ArmWidth-1.2 mm", "ArmDepth", "FloorZ+2.5 mm")
    post = m.fillet("Heel", post, 14., (4, 8))
    post = round_edges(m, post, "EdgeBreak", 2.6, lambda p, e: abs(p.z) < .001 and e.Length > 18)
    tray = housing(m, "FloorZ", "TrayHeight-LidThickness")
    tray = round_edges(m, tray, "LowerLip", 2.,
                       lambda p, e: abs(p.z-m.doc.Dimensions.FloorZ.Value) < .001 and p.y > 1)
    d = m.doc.Dimensions
    tray = round_edges(m, tray, "CaseRim", .85,
                       lambda p, e: abs(p.z-d.ArmHeight.Value+d.LidThickness.Value) < .001 and p.y > 1)
    stock = m.join("Shell", post, tray)
    stock = round_edges(m, stock, "Elbow", 7.,
                        lambda p, e: abs(p.y-m.doc.Dimensions.MotorY.Value) < .001
                        and abs(p.z-m.doc.Dimensions.FloorZ.Value) < .001 and e.Length > 30)
    bay = chambers(m, "Bay", "ArmWidth/2-RimWall", "13 mm-RimWall", "DeckZ", "TrayHeight")
    stock = m.cut("OpenTray", stock, bay)
    # Both bearings sit flush in the tray, leaving the underside flat over the tire.
    stock = m.cut("Journal", stock, m.cyl("InnerRaceSpace", 3.25, 9, "FloorZ-1 mm"),
                  m.cyl("BottomSeat", "BearingSeat/2", 4, "FloorZ-1 mm"),
                  m.cyl("TopSeat", "BearingSeat/2", 4, "DeckZ-3 mm"))
    for name, span, bottom in (("FlangePocket", "EarWidth", "SeatZ"),
                               ("BodyPocket", "BodyWidth", "ServoZ-3 mm")):
        gap = "(ServoGap+LeadRelief)"
        tool = m.box(name, f"ServoX-{span}/2-{gap}", "-Spacing-BodyDepth/2-ServoGap",
                     bottom, span + "+2*" + gap, "BodyDepth+2*ServoGap", "ArmHeight")
        stock = m.cut("ServoWell", stock, tool)
    # Route below the ear pilot, then up through the solid shoulder outside the gears.
    wire = m.box("CableTunnel", "EndOffset", "-Spacing-LeadDepth/2", "ServoZ-2 mm",
                 "LeadX+LeadWidth/2-EndOffset", "LeadDepth", 10)
    wire = m.fillet("CableCorners", wire, 1.5, (9, 10, 11, 12))
    stock = m.cut("LeadPassage", stock, wire)
    stock = lead_passage(m, stock, "ServoZ")
    for sign in ("-", "+"):
        hole = m.cyl("PilotDrill", "Pilot/2", 8, "SeatZ-7 mm",
                     "ServoX" + sign + "EarPitch/2", "-Spacing")
        stock = m.cut("EarSeat", stock, hole)
    stock = m.cut("AxleClearance", stock, m.cyl(
        "Axle", "AxleBore/2", "ArmDepth+2 mm", "AxleHeight", 0, "MotorY-ArmDepth-1 mm", True))
    for sign in (-1, 1):
        drill = motor_slot(m, "BoltDrill", sign, "MountBore", "ArmDepth+2 mm")
        recess = motor_slot(m, "Driver", sign, "7 mm", "ArmDepth-MotorWeb+1 mm")
        stock = m.cut("MotorMount", stock, drill, recess)
    stock = lid_screws(m, stock, False)
    stock = side_ribs(m, stock)
    stock = face_truss(m, stock, tire_side=False)
    stock = face_truss(m, stock, tire_side=True)
    return m.finish(stock, ARM, GRAPHITE)


def serration(m, socket):
    # Short lands on both the crest and root of each straight-sided tooth.
    # The socket uses the same phase as the shaft. Its radii include print relief.
    major, minor = ("SocketDia", "SocketMinor") if socket else ("ShaftDia", "RootDia")
    profile = m.new("Polygon", "SocketProfile" if socket else "ShaftProfile")
    profile.Close = True
    nodes = []
    for i in range(SPLINE_TEETH):
        for fraction, diameter in ((-.1, major), (.1, major), (.4, minor), (.6, minor)):
            angle = f"({i + fraction:.1f} * 360 deg / {SPLINE_TEETH})"
            nodes.append(f"vector({diameter}/2*cos({angle});{diameter}/2*sin({angle});0)")
    m.expr(profile, "Nodes", "list(" + ";".join(nodes) + ")")
    m.locate(profile, 0, 0, -1 if socket else "CollarTop")
    solid = m.new("Extrusion", "Socket" if socket else "Spline")
    solid.Base, solid.Dir, solid.Solid = profile, V(0, 0, 1), True
    m.expr(solid, "LengthFwd", "SocketDepth+1 mm" if socket else "ShaftTop-CollarTop")
    return solid


def servo_lead(m):
    # 3.8 x 1.5 ribbon with a quarter-turn bend of radius 4 at the centreline.
    y, x, z = "-Spacing-1.9 mm", "LeadX-4 mm", "ServoZ+8.75 mm"
    lead = m.box("Lead", "EndOffset", y, "ServoZ+4 mm", x+"-EndOffset", 3.8, 1.5)
    outer = m.cyl("BendOuter", 4.75, 3.8, z, x, y, True)
    inner = m.cyl("BendInner", 3.25, 5.8, z, x, y+"-1 mm", True)
    quarter = m.box("Quarter", x, y+"-1 mm", z+"-5 mm", 5, 5.8, 5)
    bend = m.op("Common", "LeadBend", m.cut("BendRing", outer, inner), quarter)
    up = m.box("LeadUp", "LeadX-0.75 mm", y, z, 1.5, 3.8, "ArmHeight+10 mm-("+z+")")
    m.finish(m.join("ServoLead", lead, bend, up), "Servo lead", "ef741e")


def servo(m):
    # Local origin at the output axis, level with the bottom face.
    base = m.box("Case", "EndOffset-BodyWidth", "-BodyDepth/2", 0,
                 "BodyWidth", "BodyDepth", "BodyHeight")
    base = m.fillet("Mould", base, .5)
    ears = m.box("Flange", "EndOffset-BodyWidth/2-EarWidth/2", "-BodyDepth/2",
                 "EarLevel", "EarWidth", "BodyDepth", "EarThick")
    ears = m.fillet("EarRounds", ears, .5)
    for sign, offset in (("-", "-EarWidth/2-1 mm"), ("+", "+EarPitch/2")):
        hole = m.cyl("LugBore", "EarBore/2", "EarThick+2 mm", "EarLevel-1 mm",
                     "EndOffset-BodyWidth/2" + sign + "EarPitch/2")
        slot = m.box("LugSlot", "EndOffset-BodyWidth/2" + offset, -.6, "EarLevel-1 mm",
                     "(EarWidth-EarPitch)/2+1 mm", 1.2, "EarThick+2 mm")
        ears = m.cut("OpenLug", ears, hole, slot)
    shoulder = m.cyl("Shoulder", "BodyDepth/2", "CollarTop-BodyHeight", "BodyHeight")
    lobe = m.cyl("Idler", 2.5, "CollarTop-BodyHeight", "BodyHeight", -5.7)
    case = m.join("Housing", base, ears, shoulder, lobe)
    spindle = serration(m, False)
    spindle = m.cut("Spindle", spindle, m.cyl("Tap", .9, "ShaftTop-CollarTop+1 mm", "CollarTop"))
    for part, label, color in ((case, "SG90", BLUE), (spindle, "Output", "eef1e8")):
        if m.assembly:
            m.locate(part, 0, "-Spacing", "ServoZ")
        m.finish(part, label, color)
    if m.assembly:
        m.expr(spindle, "Placement.Rotation", "rotation(vector(0;0;1);Steer*Ratio)")
        servo_lead(m)
    return case


def gear(m, small):
    prefix = "Pinion" if small else "Gear"
    profile = InvoluteGearFeature.makeInvoluteGear(prefix + "Profile")
    if m.assembly:
        m.parent.addObject(profile)
    profile.Visibility = False
    m.expr(profile, "NumberOfTeeth", prefix + "Teeth")
    m.expr(profile, "Modules", "Module")
    m.expr(profile, "PressureAngle", "PressureAngle")
    # Reduce pitch thickness by j/2 on each gear, holding both radii fixed.
    m.expr(profile, "ProfileShiftCoefficient", "-Backlash/(4*Module*tan(PressureAngle))")
    m.expr(profile, "AddendumCoefficient", "1-ProfileShiftCoefficient")
    m.expr(profile, "DedendumCoefficient", "1.25+ProfileShiftCoefficient")
    profile.RootFilletCoefficient = .25
    profile.HighPrecision = True
    # A tooth points down -Y into a space on the pinion at neutral.
    blank = m.new("Extrusion", prefix + "TeethSolid")
    blank.Base, blank.Dir, blank.Solid = profile, V(0, 0, 1), True
    m.expr(blank, "LengthFwd", "FaceWidth")
    m.expr(blank, "Placement.Rotation.Angle", "90 deg + 180 deg / PinionTeeth" if small else "-90 deg")
    # Trim small overshoots at the ends of the Bezier flanks.
    limit = m.cyl("Addendum", prefix+"Radius+Module", "FaceWidth+2 mm", -1)
    blank = m.op("Common", prefix+"Tips", blank, limit)
    if small:
        blank = m.cut("PinionBlank", blank,
                      serration(m, True),
                      m.cyl("Through", "CapBore/2", "FaceWidth+2 mm", -1),
                      m.cyl("CapSeat", 2.5, "FaceWidth-SocketDepth-0.6 mm", "SocketDepth+1.6 mm"))
        if m.assembly:
            m.locate(blank, 0, "-Spacing", "GearZ")
            m.expr(blank, "Placement.Rotation", "rotation(vector(0;0;1);Steer*Ratio)")
        return m.finish(blank, SMALL, ORANGE)

    blank = m.join("HubbedGear", blank, m.cyl("Hub", 12, "HubHeight", "FaceWidth"))
    blank = m.cut("KingpinClearance", blank,
                  m.cyl("SleeveSpace", "SleeveBore/2", "FaceWidth+HubHeight+2 mm", -1))
    for sign in ("-", ""):
        x = sign + "FixPitch/2"
        blank = m.cut("FixedGear", blank,
                      m.cyl("FixingBore", 1.65, "FaceWidth+HubHeight+2 mm", -1, x),
                      m.cyl("FixingSeat", 3.1, 4.4, -1, x))
    if m.assembly:
        m.locate(blank, 0, 0, "GearZ")
    return m.finish(blank, LARGE, BRASS)


def ring(m, name, ro, ri, height, bottom, color):
    def tool(radius):
        return m.cyl(name + "Tool", radius, height, bottom)
    return m.finish(m.cut(name, tool(ro), tool(ri)), name, color)


def fixture(m):
    # Load path via the bearing inner races and metal tubes. The gear is bolted
    # to the frame separately. Top and bottom shims touch only the inner races.
    top = "GearZ+FaceWidth+HubHeight"
    plate = m.cyl("FramePad", 23, 4, top)
    plate = m.fillet("PadRound", plate, 1.5, (2, 3))
    groove = m.cut("PadRing", m.cyl("PadOuter", 13, 2, top+"+3.4 mm"),
                   m.cyl("PadInner", 11, 3, top+"+3 mm"))
    plate = m.cut("PadGroove", plate, groove)
    for center in ("-FixPitch/2", "FixPitch/2", 0):
        plate = m.cut("Pad", plate, m.cyl("Tapped", 1.5 if center else 1.6, 6, top+"-1 mm", center))
    m.finish(plate, "Frame interface", DARK)
    for sign in ("-", ""):
        x = sign+"FixPitch/2"
        bolt = m.cyl("FixThread", 1.5, 12, "GearZ+3.4 mm", x)
        head = m.cyl("FixHead", 2.75, 3, "GearZ+0.4 mm", x)
        m.finish(m.join("FrameScrew", head, bolt), "M3 gear screw", STEEL)
    ring(m, "CompressionTube", 3, 1.55, "FaceWidth+HubHeight", "GearZ", STEEL)
    ring(m, "TopShim", 2.25, 1.55, "FloorGap", "DeckZ", BRASS)
    ring(m, "Spacer", 2.25, 1.55, "DeckZ-FloorZ-6 mm", "FloorZ+3 mm", STEEL)
    ring(m, "LowerShim", 2.25, 1.55, .7, "FloorZ-0.7 mm", BRASS)
    for name, z in (("Upper", "DeckZ-3 mm"), ("Lower", "FloorZ")):
        ring(m, name+"Inner", 2.3, 1.5, 3, z, STEEL)
    head = m.cyl("PinHead", 2.75, 1.5, "FloorZ-2.2 mm")
    shaft = m.cyl("Pin", 1.5, 30, "FloorZ-0.7 mm")
    m.finish(m.join("Kingpin", head, shaft), "M3 kingpin", STEEL)
    nut = m.new("Prism", "Locknut")
    nut.Polygon, nut.Circumradius, nut.Height = 6, 3.175, 4
    m.locate(nut, 0, 0, top+"+4 mm")
    m.finish(m.cut("Retainer", nut, m.cyl("Thread", 1.5, 6, top+"+3 mm")), "M3 locknut", STEEL)


def motor(m):
    for name, z in (("Upper", "DeckZ-3 mm"), ("Lower", "FloorZ")):
        ring(m, name+"Outer", 4, 2.3, 3, z, DARK)
    screw = m.cyl("ServoThread", .9, 4, "GearZ+SocketDepth-2.4 mm", 0, "-Spacing")
    head = m.cyl("ServoCap", 2, 1.5, "GearZ+SocketDepth+1.6 mm", 0, "-Spacing")
    m.finish(m.join("PinionScrew", head, screw), "Servo shaft screw", STEEL)
    body = m.cyl("StatorCase", 14, 8, "AxleHeight", 0, "MotorY", True)
    for sign in ("-", ""):
        hole = m.cyl("Thread", 1.5, 6, "AxleHeight", sign+"MountPitch/2", "MotorY-1 mm", True)
        body = m.cut("Stator", body, hole)
    m.finish(body, "Drive motor / stator", DARK)
    for sign in ("-", ""):
        x = sign+"MountPitch/2"
        head = m.cyl("SocketHead", 2.75, 3, "AxleHeight", x, "MotorY-MotorWeb-3 mm", True)
        bolt = m.cyl("Bolt", 1.5, 10, "AxleHeight", x, "MotorY-MotorWeb", True)
        m.finish(m.join("MountScrew", head, bolt), "M3 x 10 " + ("L" if sign else "R"), STEEL)
    for sign in ("-", "+"):
        x = "ServoX"+sign+"EarPitch/2"
        head = m.cyl("EarHead", 1.9, 1.5, "SeatZ+EarThick", x, "-Spacing")
        # Model the minor diameter in the self-tapping region.
        screw = m.cyl("EarThread", .8, 8, "SeatZ+EarThick-8 mm", x, "-Spacing")
        m.finish(m.join("EarScrew", head, screw), "Servo screw", STEEL)


def wheel(m):
    # Local origin on the axle. Rotor, wheel disk and rim rotate as one group.
    def disc(name, r, y, length, x=0, z=0):
        return m.cyl(name, r, length, z, x, y, True)
    face = "RotorFaceY"
    rotor = disc("Bell", 14, "MotorY+8.4 mm", "MotorThickness-8.4 mm")
    rotor = m.join("Rotor", rotor, disc("Spigot", 4, face, 1.5))
    disk = m.cut("Web", disc("Disk", 23, face, 3), disc("PilotBore", 4.3, face+"-1 mm", 5))
    for i in range(3):
        a = f"({120*i} deg)"
        x, z = "6 mm*cos("+a+")", "6 mm*sin("+a+")"
        rotor = m.cut("RotorTap", rotor, disc("Thread", 1, face+"-5 mm", 6, x, z))
        disk = m.cut("WebBolt", disk, disc("Clearance", 1.15, face+"-1 mm", 5, x, z))
        shaft = disc("WheelBolt", 1, face+"-3 mm", 6, x, z)
        head = disc("WheelHead", 1.9, face+"+3 mm", 1.6, x, z)
        m.finish(m.join("RimScrew", shaft, head), "M2 rim screw", DARK)
    for i in range(6):
        a = f"({60*i} deg)"
        disk = m.cut("Window", disk, disc("Port", 5.4, face+"-1 mm", 5,
                     "15 mm*cos("+a+")", "15 mm*sin("+a+")"))
    m.finish(rotor, "Drive motor / rotor", BRASS)
    rim = m.cut("Barrel", disc("Drum", 26, -13, 26), disc("Bore", 21.5, -14, 28))
    m.finish(m.join("WheelRim", rim, disk), "Wheel", STEEL)
    tire = disc("Tread", "TireDiameter/2", "-WheelWidth/2", "WheelWidth")
    tire = m.fillet("Shoulders", tire, 3., (2, 3))
    tire = m.cut("Radial", tire, disc("RimSeat", 26, "-WheelWidth/2-1 mm", "WheelWidth+2 mm"))
    for y in (-7.5, -1., 5.5):
        groove = m.cut("Groove", disc("Outside", "TireDiameter/2+1 mm", y, 2),
                       disc("Root", "TireDiameter/2-1.6 mm", y, 2))
        tire = m.cut("Tire", tire, groove)
    # Opposed shoulder cuts. Use one compound so editing the tire only
    # recomputes a single boolean for the entire directional tread.
    tools = []
    for angle in range(0, 360, 20):
        for side, skew in ((1, 32), (-1, 148)):
            cutter = m.new("Box", "Sipe")
            cutter.Length, cutter.Width, cutter.Height = 1.35, 16, 3
            m.expr(cutter, "Placement",
                   f"placement(vector(0;0;0);rotation(vector(0;1;0);{angle} deg)) * "
                   f"placement(vector(0;{side*1.8} mm;TireDiameter/2-1.5 mm);"
                   f"rotation(vector(0;0;1);{skew} deg))")
            tools.append(cutter)
    pattern = m.new("Compound", "TreadPattern")
    pattern.Links = tools
    tire = m.cut("DirectionalTread", tire, pattern)
    m.finish(tire, "Radial tire", "25292f")


def hinge(joints, name, first, second, axle=False):
    joint = joints.newObject("App::FeaturePython", name)
    JointObject.Joint(joint, JointObject.JointTypes.index("Revolute"))
    JointObject.ViewProviderJoint(joint.ViewObject)
    # Component coordinate systems avoid unstable references to individual edges.
    joint.Detach1 = joint.Detach2 = True
    joint.Reference1, joint.Reference2 = (first, ["", ""]), (second, ["", ""])
    if axle:
        joint.setExpression("Placement1",
                            "placement(vector(0;0;Dimensions.AxleHeight);rotation(vector(1;0;0);-90 deg))")
        joint.Placement2 = App.Placement(V(), App.Rotation(V(1, 0, 0), -90))
    joint.Visibility = False


def assembly(m):
    assy = m.doc.addObject("Assembly::AssemblyObject", "Assembly")
    joints = assy.newObject("Assembly::JointGroup", "Joints")
    m.parent = fixed = assy.newObject("App::Part", "Frame")
    gear(m, False)
    fixture(m)
    m.parent = moving = assy.newObject("App::Part", "Carrier")
    knuckle(m)
    cover(m)
    servo(m)
    gear(m, True)
    motor(m)
    m.parent = rolling = assy.newObject("App::Part", "Rolling")
    wheel(m)
    m.expr(moving, "Placement", "placement(vector(0;0;0);rotation(vector(0;0;1);Steer))")
    m.expr(rolling, "Placement", "Carrier.Placement * placement(vector(0;0;AxleHeight);"
           "rotation(vector(0;1;0);Roll))")
    m.doc.recompute()
    ground = joints.newObject("App::FeaturePython", "Ground")
    JointObject.GroundedJoint(ground, fixed)
    JointObject.ViewProviderGroundedJoint(ground.ViewObject)
    ground.Visibility = False
    hinge(joints, "SteeringJoint", fixed, moving)
    hinge(joints, "WheelJoint", moving, rolling, True)
    joints.Visibility = False
    return assy


def visible_parts(doc):
    if hasattr(doc, "Frame"):
        objects = (o for p in (doc.Frame, doc.Carrier, doc.Rolling) for o in p.Group)
    else:
        objects = doc.Objects
    return [o for o in objects if o.Visibility and hasattr(o, "Shape")]


def check_doc(doc, title):
    doc.recompute()
    bad = [(o.Name, o.getStatusString()) for o in doc.Objects if not o.isValid()]
    assert not bad, bad
    parts = visible_parts(doc)
    assert len(parts) == {SERVO: 2, ASM: 34}.get(title, 1), [o.Name for o in parts]
    for obj in parts:
        shape = obj.Shape
        assert shape.isValid() and len(shape.Solids) == 1 and shape.Volume > 0, obj.Label
        if obj.Label in (SMALL, LARGE):
            d = doc.Dimensions
            r = (d.PinionRadius if obj.Label == SMALL else d.GearRadius).Value
            count = int(d.PinionTeeth if obj.Label == SMALL else d.GearTeeth)
            center = obj.Placement.Base + V(0, 0, d.FaceWidth.Value/2)
            circle = Part.makeCircle(r, center)
            assert len(circle.section(shape).Vertexes) == 2 * count, obj.Label
    return parts


def fit_strip(m):
    """Three through sockets for checking the SG90 and the actual printer."""
    plate = Part.makeBox(27, 9, 2.3, V(-13.5, -4.5, 0))
    plate = plate.cut(Part.makeCylinder(1.2, 4, V(-13.5, 0, -1)))
    gap = m.doc.Dimensions.SplineGap.Value
    for x, delta in ((-9, -.03), (0, 0), (9, .04)):
        # Offset the actual socket vertices radially, as SplineGap does.
        points = []
        for vertex in m.doc.SocketProfile.Nodes:
            p = V(vertex)
            points.append(p * (1 + delta / p.Length) + V(x, 0, -1))
        wire = Part.makePolygon(points + [points[0]])
        plate = plate.cut(Part.Face(wire).extrude(V(0, 0, 4)))
    print("SG90 fit strip radial clearances (mm)", gap-.03, gap, gap+.04)
    assert plate.isValid() and len(plate.Solids) == 1
    return plate


def write_stl(shape, path):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.003,
                                  AngularDeflection=.1, Relative=False)
    mesh.write(str(path))
    mesh = Mesh.Mesh(str(path))
    assert mesh.isSolid() and mesh.countComponents() == 1
    assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
    assert not mesh.hasNonUniformOrientedFacets()
    assert abs(mesh.Volume / shape.Volume - 1) < .001
    print(path.stem, mesh.CountFacets, "facets", mesh.Volume, "mm^3")
    return path


def main(output_dir=HERE, overrides=None):
    """Generate all documents together. Spreadsheet values include their units."""
    values = overrides or {}
    keys = {k for group in [SUPPORT, CASE, PAIR, SPLINE, PINION, GEAR, CABLE, DRIVE, TRUSS]
            for k, value, _ in group if not str(value).startswith("=")}
    if set(values) - keys:
        raise ValueError(set(values) - keys)
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    jobs = {ARM: knuckle, COVER: cover, SERVO: servo, SMALL: lambda m: gear(m, True),
            LARGE: lambda m: gear(m, False), ASM: assembly}
    targets = {output / (title + ".FCStd") for title in jobs}
    if any(d.FileName and Path(d.FileName).resolve() in targets for d in App.listDocuments().values()):
        raise RuntimeError("Close the existing design documents before regeneration")
    with TemporaryDirectory() as temp:
        files = []
        for title, build in jobs.items():
            model = Model(title, values)
            path = Path(temp) / (title + ".FCStd")
            try:
                obj = build(model)
                check_doc(model.doc, title)
                view = Gui.activeDocument().activeView()
                yaw = 66 if title in (ASM, ARM) else 30
                tilt = 67 if title in (ASM, ARM) else 36
                if title == SMALL:
                    tilt = 152  # Show the splined underside on opening.
                view.setCameraOrientation(App.Rotation(V(0, 0, 1), yaw) * App.Rotation(V(1, 0, 0), tilt))
                view.fitAll()
                model.doc.saveAs(str(path))
                files.append(path)
                if title in (ARM, COVER, SMALL, LARGE):
                    files.append(write_stl(obj.Shape, path.with_suffix(".stl")))
                if title == SMALL:
                    files.append(write_stl(fit_strip(model), path.with_name("SG90_Spline_Test.stl")))
            finally:
                App.closeDocument(model.doc.Name)
            doc = App.openDocument(str(path))
            try:
                print(title, len(check_doc(doc, title)), "solids after reopening")
            finally:
                App.closeDocument(doc.Name)
        for path in files:
            shutil.copyfile(path, output / path.name)


if __name__ == "__main__":
    main()
