"""FreeCAD 26.3 GUI: runpy.run_path(path)["main"](). Lengths in mm."""
import re
import runpy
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
UPPER, LOWER, MOUNT = "Swing_Arm_Upper", "Swing_Arm_Lower", "Fender_Mount"
SWING, AXLE = "Swing_Assembly", "Wheel_Axle"
COVER, SHROUD = "Steering_Gear_Cover", "Motor_Cover"
LEFT, RIGHT, INSERT = "Steering_Carrier_Left", "Steering_Carrier_Right", "Servo_Seat"
FORK, MOTOR, DRIVER = "Kingpin_Support", "Motor_2208_80T", "Drive_Pinion"
SERVO, SMALL, LARGE, ASM = "SG90", "Steering_Pinion", "Steering_Gear", "Assembly"
REAR = HERE.parent / "rear_wheel"
wheel_design = runpy.run_path(str(REAR / "generate_wheel.py"))
RIM, TRIM = "wheel", "wheel_trim"
FENDER = "Fender"
PANEL, INLAY = "Carrier_Fairing", "Carrier_Inlay"
DRIVE = wheel_design["DRIVE"]
MOTION = [
    ("Steer", "0 deg", "操舵角（目標 ±47°）"),
    ("Roll", "0 deg", "車輪回転角"),
    ("Caster", "15 deg", "後傾角（進行 +X、上端は −X 側）"),
    ("Suspension", "0 deg", "サス角指令（正で上昇）"),
    ("SwingLimit", "4 deg", "仮の上下限"),
    ("SteerLimit", "47 deg", "キングピン回転上限"),
    ("Swing", "=min(SwingLimit;max(-SwingLimit;Suspension))", "制限後のサス角"),
    ("SteeringAngle", "=min(SteerLimit;max(-SteerLimit;Steer))", "制限後のキングピン角"),
]
SUPPORT = [
    ("ArmHeight", 80, "図面基準から蓋までの高さ"),
    ("TrayHeight", 18, "ギア収納部高さ"),
    ("ArmWidth", 82, "トレー基本幅（前端張出しを除く）"),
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
    ("KingpinDia", 3, "キングピン径"),
    ("PinBearingOD", 8, "キングピン軸受外径"),
    ("PinBearingWidth", 3, "キングピン軸受幅"),
    ("BearingSeat", "=PinBearingOD+0.1 mm", "軸受座径"),
    ("RimWall", 2.4, "トレー周壁"),
    ("FloorGap", .7, "歯車下面とトレー床の隙間"),
    ("CoverPitch", 76, "カバーねじ間隔"),
    ("HubGap", .8, "固定ボスとカバーの半径隙間"),
    ("PanelDepth", 4, "左側化粧パネルの厚さ"),
    ("PostWidth", 54, "左キャリア幅"),
    ("LidThickness", 1.6, "着脱カバー厚さ"),
    ("WheelWidth", 27, "タイヤ幅"),
    ("TireDiameter", 66, "タイヤ径"),
]
TRUSS = [
    ("TrussDepth", 1.8, "両面のモーター周辺の掘り込み深さ"),
    ("TrussTopDepth", .3, "両面のサーボ収納部の掘り込み深さ"),
]
CABLE = [
    ("LeadX", 23, "上面配線口の中心 X"),
    ("LeadWidth", 5, "上面配線口の幅 X"),
    ("LeadDepth", 9.5, "上面配線口の奥行 Y"),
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
    ("PinionTeeth", "38", "小歯車歯数"),
    ("GearTeeth", "68", "固定歯車歯数"),
    ("FaceWidth", 8, "歯幅"),
    ("Backlash", .20, "円周バックラッシ合計"),
    ("PinionRadius", "=Module * PinionTeeth / 2", "小歯車基準円半径"),
    ("GearRadius", "=Module * GearTeeth / 2", "大歯車基準円半径"),
    ("CenterAdjust", 0, "操舵中心距離の補正"),
    ("Spacing", "=GearRadius + PinionRadius + CenterAdjust", "軸間距離"),
    ("Ratio", "=GearTeeth / PinionTeeth", "サーボ角 / 操舵角"),
]
SPLINE_TEETH = 21
SPLINE_TEST_GAPS = (.15, .25, .35)  # Radial clearances in mm, starting at the notch.
SPLINE = [
    ("ShaftDia", 4.6, "出力軸の山径"),
    ("RootDia", 4.1, "出力軸の谷径（仮定）"),
]
PINION = [
    ("SplineGap", SPLINE_TEST_GAPS[0], "セレーションの半径方向の逃げ"),
    ("SocketDia", "=ShaftDia+2*SplineGap", "穴の大径"),
    ("SocketMinor", "=RootDia+2*SplineGap", "穴の小径"),
    ("SocketDepth", 2.3, "軸の差込深さ"),
    ("CapBore", 2.2, "軸端ねじ通し径"),
]
GEAR = [
    ("SectorWidth", 60, "固定歯車の側面図幅"),
    ("SleeveBore", 6.4, "金属カラー通し径"),
    ("HubHeight", 5.3, "車体取付ボス突出量"),
    ("FixPitch", 16, "固定ねじピッチ"),
]
YOKE = [
    ("AxleX", 15, "キングピンから車軸までの前方オフセット"),
    ("AxleLength", 70, "車軸首下長"),
    ("WheelBearingOD", 8, "ホイール軸受外径"),
    ("WheelBearingWidth", 4, "ホイール軸受幅"),
    ("BearingSpan", 43, "ホイール軸受の中心間"),
    ("WheelBearingSeat", "=WheelBearingOD+0.1 mm", "両キャリアの車軸用軸受座径"),
    ("WheelBoss", 8, "車軸支持ボス半径"),
    ("MotorGap", 1.3, "モーター周囲半径隙間"),
    ("ShroudWall", 2, "モーターカバー厚"),
    ("ShroudSeat", 1.6, "カバー前板厚"),
    ("DriveFaceGap", .7, "駆動歯車背面とカバーの隙間"),
    ("ShroudGap", .6, "駆動ボスの片側隙間"),
    ("KingY", 29, "タイヤ中心からキングピンまで"),
    ("SupportSpan", 71.7, "固定上下腕の内法"),
    ("PostRadius", 7, "右軸受筒半径"),
    ("RightDepth", 7, "モーター支持板の厚さ"),
    ("RightWidth", 70, "モーター支持板の幅"),
    ("MountPitch", 20, "2208-80T 固定ねじピッチ"),
    ("MotorThickness", 25, "2208-80T 取付面間"),
    ("MotorAngle", "36.869897646 deg", "車軸から見た駆動軸方向"),
]
LAYOUT = [
    ("FloorZ", "=ArmHeight - TrayHeight", "トレー下面"),
    ("DeckZ", "=FloorZ + 7 mm", "トレー床上面"),
    ("GearZ", "=DeckZ + FloorGap", "歯車下面"),
    ("PostY", "=-Spacing + ArmDepth / 2", "左キャリア内面"),
    ("ServoX", "=EndOffset - BodyWidth / 2", "サーボ中心 X"),
    ("ServoZ", "=GearZ - CollarTop - 0.2 mm", "サーボ底面"),
    ("SeatZ", "=ServoZ + EarLevel", "フランジ座面"),
    ("SideGap", "=-PostY - KingY - WheelWidth / 2", "タイヤ側面の隙間"),
    ("AxleHeight", "=FloorZ - TireTopGap - TireDiameter / 2", "図面基準から車軸まで"),
    ("MotorX", "=AxleX+DriveSpacing*cos(MotorAngle)", "モーター前後位置"),
    ("MotorZ", "=AxleHeight+DriveSpacing*sin(MotorAngle)", "モーター軸高"),
    ("RotorFaceY", "=-KingY+DriveEnd-RimWidth/2+1 mm+NeckLength", "ローター取付面"),
    ("MotorY", "=RotorFaceY+MotorThickness", "固定子取付面"),
    ("ShroudY", "=RotorFaceY-NeckLength+DriveFaceGap", "カバー前端"),
    ("RightSeatY", "=PostY+BearingSpan-WheelBearingWidth", "右軸受内側面"),
    ("TopZ", "=GearZ+FaceWidth+HubHeight", "固定上腕下面"),
    ("FootZ", "=TopZ-SupportSpan", "固定下腕上面"),
    ("BaseZ", "=FootZ+0.7 mm", "下軸受下面"),
]


WING = [
    ("FenderDepth", 10, "フェンダー半径方向の厚さ"),
    ("MountThickness", 1.2, "フェンダー取付シム厚"),
    ("FenderExtra", 2.4, "タイヤに対する幅の増分"),
    ("FenderOffset", 0.7, "左側へのオフセット"),
    ("FenderWidth", "=WheelWidth+FenderExtra", "フェンダー幅"),
    ("FenderY", "=-KingY-FenderWidth/2-FenderOffset", "駆動ピニオンを避けた左端位置"),
    ("FenderInner", "=TireDiameter/2+TireTopGap", "フェンダー内半径"),
    ("FenderOuter", "=FenderInner+FenderDepth", "フェンダー外半径"),
    ("FenderRise", 3.2, "トレーへのはめ込み深さ"),
    ("FenderPitch", 40, "取付ねじの前後ピッチ"),
    ("FenderFit", .3, "トレー取付溝の片側隙間"),
    ("FrontLift", 4, "車軸からフェンダー前端までの高さ"),
    ("RearLift", 16, "車軸からフェンダー後端までの高さ"),
]
ARM = [
    ("PinLength", 95, "キングピン首下長"),
    ("ArmLength", 200, "サスアーム上腕の端面間"),
    ("TipOffset", 15, "車輪側端面からキングピンまで"),
    ("ArmBreadth", 35, "サスアーム幅"),
    ("ArmPlan", "30 deg", "上面図で進行方向とサスアームがなす鋭角"),
    ("ArmAzimuth", "=atan(tan(ArmPlan)*cos(Caster))", "キャスター投影を補正した方位角"),
    ("ForkGauge", 5, "下腕厚"),
    ("ForkTop", 12, "上腕厚"),
    ("ReturnWidth", 14, "下腕の幅"),
    ("WebOffset", 64, "上腕中心線から側壁外面まで"),
    ("WebDepth", 12, "側壁の断面幅"),
    ("HeelZ", "=FootZ-ForkGauge+12 mm", "下腕外端の下面"),
    ("PivotInset", 6, "車体側端面からサス軸まで"),
    ("PivotDiameter", 3, "M3サス軸径"),
    ("PivotGap", 0.1, "サス軸の片側隙間"),
    ("PivotS", "=ArmLength-TipOffset-PivotInset", "キングピンからサス軸までの長手寸法"),
    ("PivotZ", "=TopZ+ForkTop/2", "サス軸高さ"),
    ("ArmPocketDepth", 1.2, "上アーム上面のトラス彫り込み深さ"),
    ("BracePocketDepth", 1, "下アーム両側のトラス彫り込み深さ（幅方向）"),
]


STEEL, DARK, GRAPHITE = "909aaa", "202737", "50586b"
PEARL, SILVER = "f3f5fc", "afb8c8"
BRASS, ORANGE, BLUE = "cc9150", "f49a28", "2362ac"


class Model:
    def __init__(self, title, values):
        self.doc = self.parent = App.newDocument(title)
        self.assembly = title in (ASM, SWING)
        layout = [SUPPORT, CASE, PAIR, GEAR, CABLE, TRUSS, DRIVE, YOKE, LAYOUT]
        if not self.assembly:
            layout.insert(0, MOTION[2:3])
        groups = {UPPER: [*layout, ARM], LOWER: [*layout, ARM], MOUNT: [*layout, WING],
                  AXLE: layout, SWING: [MOTION, *layout, ARM, WING],
                  PANEL: layout, INLAY: layout, TRIM: [DRIVE], LEFT: [*layout, WING], FENDER: [*layout, WING],
                  SHROUD: layout, RIGHT: layout, FORK: [*layout, ARM], INSERT: layout, COVER: layout,
                  SERVO: [CASE, SPLINE], SMALL: [PAIR, SPLINE, PINION], LARGE: [PAIR, GEAR],
                  DRIVER: [DRIVE], RIM: [DRIVE], MOTOR: layout,
                  ASM: [MOTION, *layout, ARM, WING, SPLINE, PINION]}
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


def cable_tunnel(m, stock):
    wire = m.box("CableTunnel", "EndOffset", "-Spacing-LeadDepth/2", "ServoZ-2 mm",
                 "LeadX+LeadWidth/2-EndOffset", "LeadDepth", 10)
    wire = m.fillet("CableCorners", wire, 1.5, (9, 10, 11, 12))
    return m.cut("LeadPassage", stock, wire)


def lead_passage(m, stock, bottom, sign=""):
    duct = m.box("LeadDuct", sign+"LeadX-LeadWidth/2", "-Spacing-LeadDepth/2", bottom,
                 "LeadWidth", "LeadDepth", "ArmHeight")
    return m.cut("LeadPassage", stock, m.fillet("DuctCorners", duct, 1.5))


def seat_drill(m, radius, length):
    return m.cyl("SeatCrossDrill", radius, length, "SeatZ-3.5 mm",
                 12, "PostY-ArmDepth-1 mm", True)


def servo_seat(m):
    # A removable saddle supports the short end of the servo.
    seat = m.box("Saddle", "EndOffset+0.55 mm", "-Spacing-BodyDepth/2-0.2 mm",
                 "ServoZ-3 mm", "BodyWidth-2*EndOffset+ServoGap+LeadRelief-0.8 mm",
                 "BodyDepth+0.4 mm", "EarLevel+3 mm")
    seat = cable_tunnel(m, seat)
    seat = m.cut("SaddleSeat", seat, m.cyl("PilotDrill", "Pilot/2", 8, "SeatZ-7 mm",
                 "ServoX+EarPitch/2", "-Spacing"), seat_drill(m, "Pilot/2", 12))
    if m.assembly:
        head = m.cyl("SeatHead", 1.9, 1.5, "SeatZ-3.5 mm", 12, "PostY-ArmDepth-PanelDepth+0.5 mm", True)
        shaft = m.cyl("SeatThread", .8, 12, "SeatZ-3.5 mm", 12, "PostY-ArmDepth-PanelDepth+2 mm", True)
        m.finish(m.join("SeatScrew", head, shaft), "M2 seat screw", STEEL)
    else:
        m.locate(seat, 0, "Spacing", "3 mm-ServoZ")
    return m.finish(seat, INSERT, "6f98a8")


def truss(m, stock, y, depth, triangles):
    cutters = []
    for points in triangles:
        profile = m.new("Polygon", "TrussProfile")
        profile.Close = True
        profile.Nodes = [V(x, 0, z) for x, z in points]
        m.locate(profile, 0, y, 0)
        tool = m.new("Extrusion", "TrussPocket")
        tool.Base, tool.Dir, tool.Solid = profile, V(0, 1, 0), True
        m.expr(tool, "LengthFwd", depth+"+1 mm")
        cutters.append(m.fillet("TrussRounds", tool, 1., (1, 2, 5)))
    pattern = m.new("Compound", "TrussPattern")
    pattern.Links = cutters
    return m.cut("Truss", stock, pattern)


def housing(m, z, h, inside=False):
    # Neck down around the servo, keeping the full sector sweep clear.
    wall = "RimWall" if inside else "0 mm"
    a, b = "ArmWidth/2-"+wall, "PostWidth/2+3 mm-"+wall
    points = [(a, "32 mm-"+wall), (a, "-22 mm"), (b, "-Spacing+8 mm"),
              (b, "-Spacing-24 mm+"+wall)]
    # The longer shoulder covers the motor plate.
    points += [("-("+x+")", y) for x, y in reversed(points)]
    points[0] = (a+"+6 mm", points[0][1])
    points[1] = (a+"+6 mm", points[1][1])
    profile = m.new("Polygon", "Outline")
    profile.Close = True
    m.expr(profile, "Nodes", "list("+";".join(f"vector({x};{y};0)" for x, y in points)+")")
    m.locate(profile, 0, 0, z)
    shell = m.new("Extrusion", "Tray")
    shell.Base, shell.Dir, shell.Solid = profile, V(0, 0, 1), True
    m.expr(shell, "LengthFwd", h)
    return round_edges(m, shell, "TrayCorners", 10 if inside else 12,
                       lambda p, e: e.BoundBox.ZLength > 1)


def lid_holes(m, piece, lid):
    for sign in ("-", ""):
        for y in ("-Spacing+9 mm", "10 mm"):
            x = sign+("PostWidth/2" if y.startswith("-") else "CoverPitch/2")
            if lid:
                hole = m.cyl("LidBore", 1.15, 5, "ArmHeight-3 mm", x, y)
                if m.assembly:
                    head = m.cyl("LidHead", 1.9, 1.5, "ArmHeight", x, y)
                    shaft = m.cyl("LidShaft", .8, 8, "ArmHeight-8 mm", x, y)
                    m.finish(m.join("LidScrew", head, shaft), "M2 cover screw", STEEL)
            else:
                boss = m.cyl("LidBoss", 3, "TrayHeight-LidThickness-2 mm", "FloorZ+2 mm", x, y)
                piece = m.join("Lug", piece, boss)
                hole = m.cyl("LidPilot", "Pilot/2", 10, "ArmHeight-9 mm", x, y)
            piece = m.cut("LidSeat", piece, hole)
    return piece


def cover(m):
    lid = housing(m, "ArmHeight-LidThickness", "LidThickness")
    lid = round_edges(m, lid, "RolledEdge", 1.25,
                      lambda p, e: abs(p.z-m.doc.Dimensions.ArmHeight.Value) < .001)
    for y, r, bezel in [(0, "12 mm+HubGap", 16), ("-Spacing", 2.7, 19)]:
        rim = m.cut("Bezel", m.cyl("Outer", bezel, 1, "ArmHeight-0.4 mm", 0, y),
                    m.cyl("Inner", bezel-1, 3, "ArmHeight-1 mm", 0, y))
        lid = m.cut("Groove", lid, rim, m.cyl("Access", r, 5, "ArmHeight-3 mm", 0, y))
    lid = lid_holes(m, lead_passage(m, lid, "ArmHeight-3 mm"), True)
    if not m.assembly:
        m.locate(lid, 0, 0, "LidThickness-ArmHeight")
    return m.finish(lid, COVER, PEARL)


def clamp_points():
    return [(0, "11 mm"), (0, "MotorY+RightDepth/2"), (28, "MotorY+RightDepth/2")]


def fairing(m):
    # Smooth service panel above the journal, with a recessed dark insert.
    outer = "PostY-ArmDepth-PanelDepth"
    panel = m.box("Panel", "-PostWidth/2", outer, "AxleHeight", "PostWidth", "PanelDepth",
                  "FloorZ-AxleHeight-0.4 mm")
    panel = round_edges(m, panel, "LeadingCorner", 14,
                        lambda p, e: e.BoundBox.YLength > 1 and p.x < 0 and p.z < 30)
    panel = round_edges(m, panel, "TrailingCorner", 8,
                        lambda p, e: e.BoundBox.YLength > 1 and p.x > 0 and p.z < 30)
    panel = round_edges(m, panel, "Shoulders", 5, lambda p, e: e.BoundBox.YLength > 1 and p.z > 58)
    panel = round_edges(m, panel, "PanelRoll", 2.8,
                        lambda p, e: abs(p.y-m.doc.Dimensions.PostY.Value+m.doc.Dimensions.ArmDepth.Value
                                         +m.doc.Dimensions.PanelDepth.Value) < .001)
    panel = m.cut("AxleAccess", panel, m.cyl("NutSpace", "WheelBoss+0.3 mm", "PanelDepth+2 mm",
                  "AxleHeight", "AxleX", outer+"-1 mm", True))
    for x, z in ((12, "SeatZ-3.5 mm"), (-10, "AxleHeight+14.5 mm")):
        panel = m.cut("ServiceHole", panel,
                      m.cyl("HeadSeat", 2.2, 3, z, x, outer+"-1 mm", True),
                      m.cyl("Bolt", 1.15, "PanelDepth+2 mm", z, x, outer+"-1 mm", True))
    panel = m.cut("AccentSeat", panel, capsule(m, True))
    if not m.assembly:
        m.expr(panel, "Placement", "placement(vector(0;-AxleHeight;PostY-ArmDepth);rotation(vector(1;0;0);-90 deg))")
    return m.finish(panel, PANEL, PEARL)


def capsule(m, tool):
    gap = "0.15 mm" if tool else "0 mm"
    y = "PostY-ArmDepth-PanelDepth"+("-1 mm" if tool else "+0.1 mm")
    body = m.box("Lozenge", "-9 mm-"+gap, y, "AxleHeight+18 mm-"+gap,
                 "27 mm+2*"+gap, 2.5 if tool else 1.4, "6 mm+2*"+gap)
    return m.fillet("Ends", body, 3 if tool else 2.85, (2, 4, 6, 8))


def insert(m):
    mark = capsule(m, False)
    mark = round_edges(m, mark, "EdgeRoll", .5, lambda p, e: abs(p.y-mark.Shape.BoundBox.YMin) < .001)
    if not m.assembly:
        m.expr(mark, "Placement", "placement(vector(-4.5 mm;-AxleHeight-21 mm;"
               "PostY-ArmDepth-PanelDepth+1.5 mm);rotation(vector(1;0;0);-90 deg))")
    return m.finish(mark, INLAY, DARK)


def fender_mounts():
    # Use the same diagonal mounting pattern for the tray and the arch.
    for side in ("-", "+"):
        yield "AxleX"+side+"FenderPitch/2", "-KingY"+side+"4 mm"


def fender_seat(m, part):
    # Mill the crown recess from below, leaving a continuous gear floor above.
    seat = m.box("ArchRecess", "AxleX-FenderOuter", "FenderY-FenderFit", "FloorZ-4 mm",
                 "2*FenderOuter", "FenderWidth+2*FenderFit", "FenderRise+4 mm")
    part = m.cut("WingSeat", part, seat)
    for x, y in fender_mounts():
        hole = m.cyl("FenderClear", 1.15, 9, "FloorZ-1 mm", x, y)
        pocket = m.cyl("FenderCounterbore", 2.2, 3, "DeckZ-2 mm", x, y)
        part = m.cut("WingMount", part, hole, pocket)
    return part


def fender_mount(m):
    # A replaceable seating shim keeps the pressed surfaces off the filleted shoulders.
    base = m.box("FenderShim", "AxleX-FenderPitch/2-3.5 mm", "-KingY-10 mm",
                 "FloorZ+FenderRise-MountThickness", "FenderPitch+7 mm", 20, "MountThickness")
    base = m.fillet("ShimRounds", base, 3)
    for x, y in fender_mounts():
        if m.assembly:
            # Low-head M2x6 bolt. Only the part inside the tapped hole is
            # simplified to the tap drill diameter for interference checks.
            face = "FloorZ+FenderRise-MountThickness"
            head = m.cyl("FenderHead", 1.9, 1.5, "DeckZ-2 mm", x, y)
            shank = m.cyl("FenderShank", 1, f"DeckZ-2 mm-({face})", face, x, y)
            thread = m.cyl("FenderThread", "Pilot/2", f"{face}-(DeckZ-8 mm)", "DeckZ-8 mm", x, y)
            m.finish(m.join("WingBolt", head, shank, thread), "M2x6 fender bolt", STEEL)
        base = m.cut("ShimBore", base, m.cyl("ShimHole", 1.15, "MountThickness+2 mm",
                     "FloorZ+FenderRise-MountThickness-1 mm", x, y))
    if not m.assembly:
        m.locate(base, "-AxleX", "KingY", "MountThickness-FloorZ-FenderRise")
    return m.finish(base, MOUNT, GRAPHITE)


def fender(m):
    # Rolled shoulders and short transverse styling lines follow the white
    # wheel guards in RobotOne_scene. The arch clears the full tyre envelope.
    def crown(name, inset):
        offset = f"{inset} mm"
        skin = m.cyl(name, "FenderOuter-"+offset, "FenderWidth-2*"+offset,
                     "AxleHeight", "AxleX", "FenderY+"+offset, True)
        return round_edges(m, skin, name+"Roll", 6-inset, lambda p, e: isinstance(e.Curve, Part.Circle))

    shell = crown("WingOutside", 0)
    bore = m.cyl("WingInside", "FenderInner", "FenderWidth+2 mm", "AxleHeight",
                 "AxleX", "FenderY-1 mm", True)
    shell = m.cut("Arch", shell, bore)
    # The front reaches farther down in local coordinates to offset caster.
    front = m.box("FrontLimit", "AxleX", "FenderY-1 mm", "AxleHeight+FrontLift",
                  "FenderOuter+1 mm", "FenderWidth+2 mm", "FenderOuter")
    rear = m.box("RearLimit", "AxleX-FenderOuter-1 mm", "FenderY-1 mm", "AxleHeight+RearLift",
                 "FenderOuter+1 mm", "FenderWidth+2 mm", "FenderOuter")
    shell = m.op("Common", "ArchEnds", shell, m.join("ArchLimits", front, rear))
    shell = round_edges(m, shell, "WingTips", 2,
                        lambda p, e: e.BoundBox.YLength > 12 and abs(p.x-m.doc.Dimensions.AxleX.Value)
                        > m.doc.Dimensions.FenderInner.Value+1)
    # A shallow groove follows the crown around both shoulders without splitting the part.
    inner = crown("SeamFloor", .55)
    for angle in (-46, 48):
        strip = m.box("StyleLine", 0, 0, 0, .9, "FenderWidth+2 mm", "FenderDepth")
        m.expr(strip, "Placement", "placement(vector(AxleX;FenderY-1 mm;AxleHeight);"
               f"rotation(vector(0;1;0);{angle} deg)) * placement(vector(-0.45 mm;0;FenderInner+2 mm);"
               "rotation(vector(0;0;1);0 deg))")
        shell = m.cut("PanelLine", shell, m.cut("Seam", strip, inner))
    flat = m.box("MountPlane", "AxleX-FenderOuter-1 mm", "FenderY-1 mm", "FloorZ+FenderRise-MountThickness",
                 "2*FenderOuter+2 mm", "FenderWidth+2 mm", "FenderDepth+1 mm")
    shell = m.cut("CrownFlat", shell, flat)
    for x, y in fender_mounts():
        # Drill through the curved wall, from the axle plane past the crown.
        pilot = m.cyl("FenderTap", "Pilot/2", "FenderOuter+1 mm", "AxleHeight", x, y)
        shell = m.cut("FenderPilot", shell, pilot)
    if not m.assembly:
        m.expr(shell, "Placement", "placement(vector(-AxleX;-KingY;FloorZ+FenderRise-MountThickness);"
               "rotation(vector(1;0;0);180 deg))")
    return m.finish(shell, FENDER, PEARL)


def left(m):
    # The trailing edge slopes down to the journal. Only its circular rim continues below the axle.
    post = m.box("Post", "-PostWidth/2", "PostY-ArmDepth", "AxleHeight", "PostWidth",
                 "ArmDepth", "FloorZ-AxleHeight+1 mm")
    post = m.fillet("LeadingEdge", post, 14, (4,))
    boss = m.cyl("WheelPad", "WheelBoss", "ArmDepth", "AxleHeight", "AxleX", "PostY-ArmDepth", True)
    post = m.join("AxleBoss", post, boss)

    tray = housing(m, "FloorZ", "TrayHeight-LidThickness")
    tray = round_edges(m, tray, "TrayLip", 2.5,
                       lambda p, e: abs(p.z-m.doc.Dimensions.FloorZ.Value) < .001)
    part = m.join("Upright", post, tray)
    part = round_edges(m, part, "Elbow", 3, lambda p, e: abs(p.y-m.doc.Dimensions.PostY.Value) < .001
                       and abs(p.z-m.doc.Dimensions.FloorZ.Value) < .001 and e.Length > 36)
    bay = housing(m, "DeckZ", "TrayHeight", True)
    part = lid_holes(m, m.cut("OpenTray", part, bay), False)
    part = m.cut("UpperBearing", part, m.cyl("Clearance", 3, 9, "FloorZ-1 mm"),
                 m.cyl("UpperSeat", "BearingSeat/2", "PinBearingWidth+1 mm", "DeckZ-PinBearingWidth"))
    for x, y in clamp_points():
        part = m.cut("TrayClamp", part, m.cyl("ClampHole", 1.65, 10, "FloorZ-1 mm", x, y),
                     m.cyl("Counterbore", 2.9, 5, "DeckZ-3.5 mm", x, y))
    for span, z in [("EarWidth", "SeatZ"), ("BodyWidth", "ServoZ-3 mm")]:
        w = span+"+2*(ServoGap+LeadRelief-ServoX)"
        pocket = m.box("ServoPocket", "-("+w+")/2", "-Spacing-BodyDepth/2-ServoGap", z,
                       w, "BodyDepth+2*ServoGap", "ArmHeight")
        part = m.cut("ServoWell", part, pocket)
    part = cable_tunnel(m, part)
    part = lead_passage(m, part, "ServoZ")
    part = m.cut("SeatCrossHole", part, seat_drill(m, 1.15, 4))
    part = m.cut("EarSeat", part, m.cyl("PilotDrill", "Pilot/2", 8, "SeatZ-7 mm",
                 "ServoX-EarPitch/2", "-Spacing"))
    part = m.cut("AxleMount", part,
                 m.cyl("AxleHole", 3.2, "ArmDepth+2 mm", "AxleHeight", "AxleX", "PostY-ArmDepth-1 mm", True),
                 m.cyl("LeftJournal", "WheelBearingSeat/2", "WheelBearingWidth+1 mm", "AxleHeight", "AxleX", "PostY-WheelBearingWidth", True))
    lower = [[(-23, 37), (-18, 27), (-12, 37)], [(-14, 26), (-4, 26), (-9, 36)],
             [(-6, 37), (1, 27), (5, 37)], [(8, 37), (14, 34), (22, 37)]]
    upper = [[(-24, 54), (-24, 41), (-13, 41)], [(-21, 56), (-10, 41), (-4, 56)],
             [(-6, 41), (7, 41), (-1, 54)], [(3, 56), (11, 41), (20, 41)],
             [(14, 56), (24, 41), (24, 56)]]
    for y in ("PostY-ArmDepth-1 mm", "PostY-TrussDepth"):
        part = truss(m, part, y, "TrussDepth", lower)
    for y in ("PostY-ArmDepth-1 mm", "PostY-TrussTopDepth"):
        part = truss(m, part, y, "TrussTopDepth", upper)
    part = m.cut("PanelPilot", part, m.cyl("PanelTap", .8, 8, "AxleHeight+14.5 mm", -10,
                 "PostY-ArmDepth-1 mm", True))
    if m.assembly:
        y = "PostY-ArmDepth-PanelDepth"
        head = m.cyl("PanelHead", 1.9, 1.5, "AxleHeight+14.5 mm", -10, y+"+0.5 mm", True)
        screw = m.cyl("PanelThread", .8, 8, "AxleHeight+14.5 mm", -10, y+"+2 mm", True)
        m.finish(m.join("PanelScrew", head, screw), "M2 panel screw", STEEL)
    return m.finish(fender_seat(m, part), LEFT, PEARL)


def motor_slot(m, sign, diameter, y, depth):
    lo, hi = ("-MountPitchMax", "-MountPitchMin") if sign < 0 else ("+MountPitchMin", "+MountPitchMax")
    x1, x2 = "MotorX"+lo+"/2", "MotorX"+hi+"/2"
    bridge = m.box("SlotWeb", x1, y, "MotorZ-("+diameter+")/2",
                   "(MountPitchMax-MountPitchMin)/2", depth, diameter)
    ends = [m.cyl("SlotEnd", diameter+"/2", depth, "MotorZ", x, y, True) for x in (x1, x2)]
    return m.join("Slot", bridge, *ends)


def right(m):
    # The wheel shaft and motor are parallel. A bridge transfers axle load to the pivot.
    plate = m.box("MotorPlate", "-PostRadius", "MotorY", "MotorZ-18 mm",
                  "RightWidth", "RightDepth", "FloorZ-MotorZ+18 mm")
    # All four edges parallel to the motor shaft, through the plate thickness.
    plate = m.fillet("PlateRounds", plate, 4, (2, 4, 6, 8))
    plate = m.cut("ShaftRelief", plate, m.cyl("MotorShaft", "AxleBore/2", 4,
                  "MotorZ", "MotorX", "MotorY-1 mm", True))
    for sign in (-1, 1):
        plate = m.cut("MotorMount", plate,
                      motor_slot(m, sign, "MountBore", "MotorY-1 mm", "RightDepth+2 mm"),
                      motor_slot(m, sign, "7 mm", "MotorY+MotorWeb", "RightDepth-MotorWeb+1 mm"))
        plate = m.cut("GuardPilot", plate, m.cyl("GuardTap", 1, 5.2, "MotorZ",
                      "MotorX"+("+" if sign > 0 else "-")+"20 mm", "MotorY-1 mm", True))
    # A small wire channel exits at the top of the end plate via a dogleg.
    groove = m.box("WireRecess", "MotorX-9 mm", "MotorY-1 mm", "MotorZ+11 mm", 5, 4, 10)
    plate = m.cut("WireBend", plate, m.fillet("LeadCorners", groove, 1, (2, 4, 6, 8)))
    opening = m.box("LeadWindow", "MotorX-9 mm", "MotorY+2 mm", "MotorZ+15 mm", 5, "RightDepth", 4)
    plate = m.cut("LeadExit", plate, m.fillet("ExitCorners", opening, 1, (2, 4, 6, 8)))
    front = [[(8, 54), (8, 37), (15, 48)], [(11, 55), (19, 48), (24, 55)],
             [(24, 26), (31, 26), (23, 34)], [(49, 26), (58, 26), (56, 35)],
             [(58, 33), (61, 29), (61, 38)]]
    rear = [[(-4, 27), (4, 27), (4, 36)], [(-4, 31), (4, 40), (-4, 46)],
            [(-4, 50), (6, 40), (6, 56)], [(7, 37), (16, 40), (10, 51)],
            [(13, 54), (19, 39), (24, 54)], [(21, 37), (23, 27), (28, 36)],
            [(26, 26), (38, 26), (31, 36)], [(35, 34), (40, 27), (46, 34)],
            [(43, 26), (56, 26), (50, 36)], [(53, 36), (60, 28), (60, 36)],
            [(25, 48), (35, 48), (30, 53)], [(36, 54), (41, 48), (48, 54)],
            [(46, 49), (54, 48), (53, 57)], [(56, 55), (56, 47), (61, 51)]]
    plate = truss(m, plate, "MotorY-1 mm", "TrussDepth", front)
    plate = truss(m, plate, "MotorY+RightDepth-TrussDepth", "TrussDepth", rear)
    pillar = m.cyl("PinColumn", "PostRadius", "FloorZ-BaseZ", "BaseZ")
    link = m.box("LoadWeb", -6, 0, "BaseZ+5 mm", 12, "MotorY+1 mm", "FloorZ-BaseZ-5 mm")
    # Keep the inset support web inside the rear R4 where it meets the plate.
    link = m.fillet("WebRadius", link, 8, (11,))
    link = round_edges(m, link, "WebShoulder", 3,
                       lambda p, e: e.BoundBox.YLength > 1 and p.x < 0
                       and abs(p.z-m.doc.Dimensions.FloorZ.Value) < 1e-6)
    boss = m.cyl("WheelPad", "WheelBoss", "MotorY+RightDepth-RightSeatY",
                 "AxleHeight", "AxleX", "RightSeatY", True)
    tie = m.box("JournalWeb", 0, "RightSeatY+1 mm", "AxleHeight-7 mm",
                "AxleX", "MotorY-RightSeatY", 14)
    part = m.join("MotorBracket", plate, link, pillar, tie, boss)
    part = m.cut("AxleBearing", part,
                 m.cyl("AxleTunnel", 3.5, "MotorY+RightDepth-RightSeatY+2 mm", "AxleHeight",
                       "AxleX", "RightSeatY-1 mm", True),
                 m.cyl("RightJournal", "WheelBearingSeat/2", "WheelBearingWidth+1 mm", "AxleHeight",
                       "AxleX", "RightSeatY-1 mm", True))
    part = m.cut("LowerBearing", part, m.cyl("ColumnBore", 3, "FloorZ-BaseZ+2 mm", "BaseZ-1 mm"),
                 m.cyl("LowerSeat", "BearingSeat/2", "PinBearingWidth+1 mm", "BaseZ-1 mm"))
    for x, y in clamp_points():
        part = m.cut("ClampPilot", part, m.cyl("Tap", 1.25, 11, "FloorZ-10 mm", x, y))
    return m.finish(part, RIGHT, SILVER)


def shroud(m):
    def tube(name, radius, offset, length, x="MotorX"):
        return m.cyl(name, radius, length, "MotorZ", x, "ShroudY"+offset, True)

    length = "MotorY-ShroudY"
    hood = tube("Can", "14 mm+MotorGap+ShroudWall", "", length)
    for sign in ("-", "+"):
        x = "MotorX"+sign+"20 mm"
        hood = m.join("MountRail", hood, tube("Rail", 3.7, "", length, x))
        hood = m.cut("ShroudSeat", hood, tube("GuardBore", 1.4, "-1 mm", length+"+2 mm", x),
                     tube("HeadPocket", 2.6, "-1 mm", 4, x))
        if m.assembly:
            head = tube("GuardHead", 2.25, "+0.5 mm", 2.5, x)
            thread = tube("GuardThread", 1, "+3 mm", 28, x)
            m.finish(m.join("ShroudBolt", head, thread), "M2.5 guard screw", STEEL)
    hood = m.cut("Cowl", hood, tube("MotorCavity", "14 mm+MotorGap", "+ShroudSeat", length),
                 tube("Throat", "NeckDia/2+ShroudGap", "-1 mm", "ShroudSeat+2 mm"))
    if not m.assembly:
        m.expr(hood, "Placement", "placement(vector(-MotorX;MotorZ;-ShroudY);rotation(vector(1;0;0);90 deg))")
    return m.finish(hood, SHROUD, GRAPHITE)


def arm_frame(m, obj, offset=""):
    # +s points from the kingpin towards the chassis, -t towards the side web.
    rotation = "placement(vector(0;0;0);rotation(vector(0;0;1);ArmAzimuth+180 deg))"
    m.expr(obj, "Placement", rotation+offset)


def arm_bore(m, stock, height):
    # Drill after rotating into the kingpin coordinates to preserve gear phase.
    arm_frame(m, stock)
    stock = m.cut("JointBore", stock, m.cyl("PivotHole", "KingpinDia/2+0.1 mm", "SupportSpan+ForkGauge+ForkTop+2 mm",
                  "FootZ-ForkGauge-1 mm"))
    for x in ("-FixPitch/2", "FixPitch/2"):
        stock = m.cut("GearBore", stock, m.cyl("M3Clear", 1.65, height, "TopZ-1 mm", x))
    return stock


def arm_cell_tools(m, triangles, axis, depth, radius):
    tools = []
    for points in triangles:
        outline = m.new("Polygon", "ArmCell")
        outline.Close = True
        nodes = [f"vector({x};{y};{z})" for x, y, z in points]
        m.expr(outline, "Nodes", "list("+";".join(nodes)+")")
        punch = m.new("Extrusion", "ArmCellPunch")
        punch.Base, punch.Dir, punch.Solid = outline, axis, True
        m.expr(punch, "LengthFwd", depth)
        tools.append(m.fillet("CellCorners", punch, radius, (1, 2, 5)))
    pattern = m.new("Compound", "ArmCells")
    pattern.Links = tools
    return pattern


def rail_lattice(m, rail):
    # Keep the kingpin lap, link screw and suspension bore clear at both ends.
    floor = "TopZ+ForkTop-ArmPocketDepth"
    cells = []
    for i in range(1, 8):
        side = 1 if i % 2 else -1
        cells.append([(f"15 mm+({i+offset:.2f})*(PivotS-42 mm)/8",
                       f"({sign})*(ArmBreadth/2-5 mm)", floor)
                      for offset, sign in ((-.89, side), (.89, side), (0, -side))])
    tools = arm_cell_tools(m, cells, V(0, 0, 1), "ArmPocketDepth+1 mm", 1.5)
    return m.cut("RailPockets", rail, tools)


def brace_lattice(m, brace, stations):
    # Follow the three ruled faces of the dogleg, stopping short of both pads.
    def between(a, b, f):
        return tuple(f"(({x})+{f:.6f}*(({y})-({x})))" for x, y in zip(a, b))

    start, first, second, end = stations
    span = [between(start, first, .2), first, second, between(second, end, .52)]
    # Limit the cutters to a shallow band on either face of the original loft.
    limits = m.new("Compound", "PocketLimits")
    sides = []
    for side in (-1, 1):
        loft = m.new("Loft", "PocketLimit")
        sections = []
        for x, y, z in span:
            profile = m.new("Polygon", "LimitSection")
            profile.Close = True
            nodes = [f"vector({x}+({dx} mm);{y}+({side})*({dy});{z})"
                     for dx, dy in ((-7.5, "5 mm-BracePocketDepth"), (7.5, "5 mm-BracePocketDepth"),
                                    (7.5, "6 mm"), (-7.5, "6 mm"))]
            m.expr(profile, "Nodes", "list("+";".join(nodes)+")")
            sections.append(profile)
        loft.Sections, loft.Solid, loft.Ruled = sections, True, True
        sides.append(loft)
    limits.Links = sides
    cells = []
    for a, b, count in zip(span, span[1:], (4, 4, 2)):
        for i in range(1, count):
            side = 1 if i % 2 else -1
            triangle = []
            # Compensate for the slope so the shallow diagonals stay wide
            # enough for two 0.4 mm extrusion paths.
            left, right = (.82, .58) if side > 0 else (.58, .82)
            for offset, sign in ((-left, side), (right, side), (0, -side)):
                x, _, z = between(a, b, (i+offset)/count)
                triangle.append((f"{x}+({sign*5.4} mm)", "-WebOffset-12 mm", z))
            cells.append(triangle)
    tools = arm_cell_tools(m, cells, V(0, 1, 0), "WebOffset+24 mm", .45)
    pockets = m.op("Common", "SideCutters", tools, limits)
    return m.cut("BracePockets", brace, pockets)


def upper_arm(m):
    top = m.box("UpperArm", "-TipOffset", "-ArmBreadth/2", "TopZ", "ArmLength", "ArmBreadth", "ForkTop")
    top = m.fillet("UpperRounds", top, 2.5)
    # Half lap at the knuckle, through-clamped by the kingpin and both gear screws.
    lap = m.box("Lap", "-TipOffset-1 mm", "-ArmBreadth/2-1 mm", "TopZ-1 mm",
                "TipOffset+11.3 mm", "ArmBreadth+2 mm", "ForkTop/2+1 mm")
    cross = m.cyl("SuspensionBore", "PivotDiameter/2+PivotGap", "ArmBreadth+2 mm",
                  "PivotZ", "PivotS", "-ArmBreadth/2-1 mm", True)
    tap = m.cyl("UpperLinkPilot", 1.25, "ForkTop-1 mm", "TopZ-1 mm", "PivotS-19 mm", "-9 mm")
    rail = m.cut("PivotRail", top, lap, cross, tap)
    rail = rail_lattice(m, rail)
    return m.finish(arm_bore(m, rail, "ForkTop+2 mm"), UPPER, SILVER)


def link_fastener(m, upper):
    # Both screws enter from below. The upper one must clear the sloping link.
    x, y = ("PivotS-19 mm", "-9 mm") if upper else ("8 mm", "-WebOffset+9 mm")
    z = "TopZ-8 mm" if upper else "HeelZ"
    screw = m.join("LinkBolt", m.cyl("BoltHead", 2.75, 3, -3),
                   m.cyl("BoltThread", 1.25, 16 if upper else 12, 0))
    arm_frame(m, screw, f" * placement(vector({x};{y};{z});rotation(vector(0;0;1);0 deg))")
    m.finish(screw, "Upper link screw" if upper else "Lower link screw", STEEL)


def lower_arm(m):
    # The two ends land on the heel and the underside of the rail.
    foot = m.box("LowerLug", "0 mm", "-WebOffset+1 mm", "HeelZ+ForkGauge", 23, 16, 10)
    pad = m.box("UpperLug", "PivotS-45 mm", "-17 mm", "TopZ-8 mm", 34, 16, 8)
    brace = m.new("Loft", "Diagonal")
    sections = []
    stations = [("13 mm", "-WebOffset+9 mm", "HeelZ+ForkGauge+3 mm"),
                ("13 mm+0.38*(PivotS-48 mm)", "-WebOffset+11 mm", "FootZ+36 mm"),
                ("13 mm+0.67*(PivotS-48 mm)", "-37 mm", "TopZ-22 mm"),
                ("PivotS-35 mm", "-12 mm", "TopZ-2 mm")]
    for s, t, z in stations:
        profile = m.new("Polygon", "BraceSection")
        profile.Close = True
        corners = [(-10, -3), (-8, -5), (8, -5), (10, -3), (10, 3), (8, 5), (-8, 5), (-10, 3)]
        nodes = [f"vector({s}+({a} mm);{t}+({b} mm);{z})" for a, b in corners]
        m.expr(profile, "Nodes", "list("+";".join(nodes)+")")
        sections.append(profile)
    brace.Sections, brace.Solid, brace.Ruled = sections, True, True
    brace = brace_lattice(m, brace, stations)
    stock = m.join("Link", m.fillet("Toe", foot, 3), brace, m.fillet("Lug", pad, 3))
    stock = m.cut("LinkMount", stock,
                  m.cyl("UpperLinkBore", 1.65, 10, "TopZ-9 mm", "PivotS-19 mm", "-9 mm"),
                  m.cyl("LowerLinkPilot", 1.25, 9, "HeelZ+ForkGauge-1 mm", 8, "-WebOffset+9 mm"))
    arm_frame(m, stock)
    return m.finish(stock, LOWER, SILVER)


def support(m):
    bridge = m.box("UpperBridge", "-TipOffset", "-WebOffset", "TopZ",
                   "TipOffset+10 mm", "WebOffset+ArmBreadth/2", "ForkTop/2")
    head = m.fillet("BridgeRounds", bridge, 2.5)
    spine = m.box("Spine", "-TipOffset", "-WebOffset", "HeelZ", "WebDepth",
                  "WebDepth", "TopZ-HeelZ+1 mm")
    head = m.join("SideWeb", head, m.fillet("SpineRounds", spine, 3))
    for upper in (True, False):
        y = "-WebOffset+WebDepth-1 mm"
        z = "TopZ-8 mm" if upper else "HeelZ+ForkGauge"
        block = m.box("Knee", "-TipOffset+3 mm", y, z, "WebDepth-6 mm", 9, 8)
        cutter = m.cyl("InsideRadius", 8, "WebDepth", z if upper else z+"+8 mm",
                       "-TipOffset", "-WebOffset+WebDepth+8 mm")
        cutter.Placement = App.Placement(V(), App.Rotation(V(0, 1, 0), 90))
        head = m.join("WebRib", head, m.cut("KneeRadius", block, cutter))

    # The lower return starts normal to the kingpin, then rises for road clearance.
    bottom = "FootZ-ForkGauge"
    outline = m.new("Polygon", "ReturnOutline")
    outline.Close = True
    points = [("0 mm", bottom), ("-9 mm", bottom), ("-33 mm", bottom+"+3.2 mm"),
              ("-WebOffset+20 mm", "HeelZ"),
              ("-WebOffset+6 mm", "HeelZ"), ("-WebOffset+6 mm", "HeelZ+ForkGauge"),
              ("-WebOffset+20 mm", "HeelZ+ForkGauge"), ("-33 mm", "FootZ+3.2 mm"),
              ("-9 mm", "FootZ"), ("0 mm", "FootZ")]
    m.expr(outline, "Nodes", "list("+";".join(f"vector(-ReturnWidth/2;{y};{z})" for y, z in points)+")")
    base = m.new("Extrusion", "ReturnBlank")
    base.Base, base.Dir, base.Solid = outline, V(1, 0, 0), True
    m.expr(base, "LengthFwd", "ReturnWidth")
    heel = m.box("Heel", "-TipOffset", "-WebOffset", "HeelZ", "TipOffset+16 mm", 20, "ForkGauge")
    foot = m.join("LowerArm", base, m.fillet("HeelRounds", heel, 3))
    foot = m.join("LowerPad", foot, m.cyl("LowerBoss", "ReturnWidth/2", "ForkGauge", bottom))
    frame = m.join("BentArm", head, foot)

    frame = m.cut("HeelBore", frame, m.cyl("HeelHole", 1.65, "ForkGauge+2 mm", "HeelZ-1 mm",
                  8, "-WebOffset+9 mm"))
    return m.finish(arm_bore(m, frame, "ForkTop+2 mm"), FORK, SILVER)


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
    m.finish(m.join("ServoLead", lead, bend, up), "Servo lead", DARK)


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
    # Spindle and pinion share the servo joint.
    if m.assembly:
        m.parent = m.doc.ServoDrive
    spindle = serration(m, False)
    spindle = m.cut("Spindle", spindle, m.cyl("Tap", .9, "ShaftTop-CollarTop+1 mm", "CollarTop"))
    if m.assembly:
        m.parent = m.doc.Carrier
    for part, label, color in ((case, "SG90", BLUE), (spindle, "Output", "eef1e8")):
        if m.assembly and part == case:
            m.locate(part, 0, "-Spacing", "ServoZ")
        m.finish(part, label, color)
    if m.assembly:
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
    if small:
        limit = m.cyl("Addendum", "PinionRadius+Module", "FaceWidth+2 mm", -1)
        blank = m.op("Common", "PinionTips", blank, limit)
        blank = m.cut("PinionBlank", blank,
                      serration(m, True),
                      m.cyl("Through", "CapBore/2", "FaceWidth+2 mm", -1),
                      m.cyl("CapSeat", 2.5, "FaceWidth-SocketDepth-0.6 mm", "SocketDepth+1.6 mm"))
        return m.finish(blank, SMALL, ORANGE)

    # Widen only the tooth arc. The taper leaves a 40 mm waist at Y=0.
    profile = m.new("Polygon", "SectorOutline")
    profile.Close = True
    points = [("SectorWidth/2", "-GearRadius-2*Module"), ("SectorWidth/2", "-14 mm"), ("20 mm", "0 mm"),
              ("13.5 mm", "13 mm")]
    points += [("-("+x+")", y) for x, y in reversed(points)]
    m.expr(profile, "Nodes", "list("+";".join(f"vector({x};{y};-1 mm)" for x, y in points)+")")
    sector = m.new("Extrusion", "SectorLimit")
    sector.Base, sector.Dir, sector.Solid = profile, V(0, 0, 1), True
    m.expr(sector, "LengthFwd", "FaceWidth+2 mm")
    sector = round_edges(m, sector, "BackCorners", 2, lambda p, e: e.BoundBox.ZLength > 1)
    blank = m.op("Common", "Sector", blank, sector)
    blank = m.join("HubbedGear", blank, m.cyl("Hub", 12, "HubHeight", "FaceWidth"))
    blank = m.cut("KingpinClearance", blank,
                  m.cyl("SleeveSpace", "SleeveBore/2", "FaceWidth+HubHeight+2 mm", -1))
    for x in ("-FixPitch/2", "FixPitch/2"):
        blank = m.cut("FixedGear", blank,
                      m.cyl("GearPilot", 1.25, 10, "FaceWidth+HubHeight-9 mm", x))
    if m.assembly:
        m.locate(blank, 0, 0, "GearZ")
    return m.finish(blank, LARGE, BRASS)


def ring(m, name, ro, ri, height, bottom, color):
    def tool(radius):
        return m.cyl(name + "Tool", radius, height, bottom)
    return m.finish(m.cut(name, tool(ro), tool(ri)), name, color)


def fixture(m):
    gear(m, False)
    # Only the inner races and shims are clamped by the M3 through shaft.
    for name, z in (("Upper", "DeckZ-PinBearingWidth"), ("Lower", "BaseZ")):
        ring(m, name+"Inner", 2.3, "KingpinDia/2", "PinBearingWidth", z, STEEL)
    ring(m, "Spacer", 2.25, "KingpinDia/2+0.05 mm", "DeckZ-BaseZ-2*PinBearingWidth", "BaseZ+PinBearingWidth", STEEL)
    ring(m, "CompressionTube", 3, "KingpinDia/2+0.05 mm", "FaceWidth+HubHeight", "GearZ", STEEL)
    ring(m, "TopShim", 2.25, "KingpinDia/2+0.05 mm", "FloorGap", "DeckZ", BRASS)
    ring(m, "LowerShim", 2.25, "KingpinDia/2+0.05 mm", .7, "FootZ", BRASS)
    head = m.cyl("PinHead", 2.75, 1.5, "FootZ-ForkGauge-1.5 mm")
    shaft = m.cyl("Pin", "KingpinDia/2", "PinLength", "FootZ-ForkGauge")
    m.finish(m.join("Kingpin", head, shaft), "M3 kingpin", STEEL)
    nut = m.new("Prism", "Locknut")
    nut.Polygon, nut.Circumradius, nut.Height = 6, 3.175, 4
    m.locate(nut, 0, 0, "TopZ+ForkTop")
    m.finish(m.cut("Retainer", nut, m.cyl("Thread", "KingpinDia/2", 6, "TopZ+ForkTop-1 mm")), "M3 locknut", STEEL)
    for x in ("-FixPitch/2", "FixPitch/2"):
        bolt = m.cyl("FixThread", 1.25, 20, "TopZ+ForkTop-20 mm", x)
        head = m.cyl("FixHead", 2.75, 3, "TopZ+ForkTop", x)
        m.finish(m.join("FrameScrew", head, bolt), "M3 gear screw", STEEL)


def carrier_fittings(m):
    for name, z in (("Upper", "DeckZ-PinBearingWidth"), ("Lower", "BaseZ")):
        ring(m, name+"Outer", "PinBearingOD/2", 2.3, "PinBearingWidth", z, DARK)
    for x, y in clamp_points():
        head = m.cyl("ClampHead", 2.75, 3, "DeckZ-3.5 mm", x, y)
        shaft = m.cyl("ClampThread", 1.25, 12, "DeckZ-15.5 mm", x, y)
        m.finish(m.join("ClampScrew", head, shaft), "M3 tray screw", STEEL)
    for sign in ("-", "+"):
        x = "MotorX"+sign+"MountPitch/2"
        head = m.cyl("SocketHead", 2.75, 3, "MotorZ", x, "MotorY+MotorWeb", True)
        bolt = m.cyl("Bolt", 1.5, 10, "MotorZ", x, "MotorY+MotorWeb-10 mm", True)
        m.finish(m.join("MountScrew", head, bolt), "M3 motor screw", STEEL)
        x = "ServoX"+sign+"EarPitch/2"
        head = m.cyl("EarHead", 1.9, 1.5, "SeatZ+EarThick", x, "-Spacing")
        screw = m.cyl("EarThread", .8, 8, "SeatZ+EarThick-8 mm", x, "-Spacing")
        m.finish(m.join("EarScrew", head, screw), "Servo screw", STEEL)


def servo_drive(m):
    small = gear(m, True)
    m.locate(small, 0, 0, "GearZ-ServoZ")
    screw = m.cyl("ServoThread", .9, 4, "GearZ-ServoZ+SocketDepth-2.4 mm")
    head = m.cyl("ServoCap", 2, 1.5, "GearZ-ServoZ+SocketDepth+1.6 mm")
    m.finish(m.join("PinionScrew", head, screw), "Servo shaft screw", STEEL)


def motor(m):
    # Local +Z points out of the rotor. Origin is the pinion contact face.
    stator = m.cyl("StatorCase", 14, 8, "-MotorThickness")
    for x in ("-MountPitch/2", "MountPitch/2"):
        stator = m.cut("Stator", stator, m.cyl("Thread", 1.5, 6, "-MotorThickness-1 mm", x))
    if m.assembly:
        m.locate(stator, "MotorX", "RotorFaceY", "MotorZ")
        stator.Placement = App.Placement(V(), App.Rotation(V(1, 0, 0), 90))
        m.parent = m.doc.Rotor
    m.finish(stator, "2208 stator", DARK)
    bell = m.cyl("Bell", 14, "MotorThickness-8.4 mm", "-MotorThickness+8.4 mm")
    bell = m.join("RotorBody", bell, m.cyl("Spigot", 4, 1.5, 0))
    for angle in range(0, 360, 120):
        x = f"RotorPCD/2*cos({angle} deg)"
        y = f"RotorPCD/2*sin({angle} deg)"
        bell = m.cut("RotorTap", bell, m.cyl("Tap", 1, 4, -2.8, x, y))
        if m.assembly:
            head = m.cyl("RotorHead", 1.9, 1.6, "PinionWeb", x, y)
            shaft = m.cyl("RotorBolt", 1, 10, "PinionWeb-10 mm", x, y)
            m.finish(m.join("RotorScrew", head, shaft), "M2 rotor screw", STEEL)
    return m.finish(bell, "2208 rotor", BRASS)


def bearing_seats(m):
    # The outer rings stay with the carriers, one on either side of the wheel.
    for name, y in (("Left", "PostY-WheelBearingWidth"), ("Right", "RightSeatY")):
        def disc(r):
            return m.cyl("Race", r, "WheelBearingWidth", "AxleHeight", "AxleX", y, True)
        m.finish(m.cut(name+"Bearing", disc("WheelBearingOD/2"), disc(2.3)), name+" outer race", DARK)


def axle(m):
    # Wheel-local Y runs along the continuous rotating shaft.
    def disc(name, radius, y, size):
        return m.cyl(name, radius, size, 0, 0, y, True)

    def bush(name, radius, y, size, bore="WheelBore/2"):
        shell = disc("Bush", radius, y, size)
        hole = disc("JournalTool", bore, y, size)
        m.finish(m.cut(name, shell, hole), name, STEEL)

    left = "(PostY+KingY)"
    right = "(RightSeatY+KingY)"
    end = right+"+WheelBearingWidth+4 mm"
    start = "("+end+"-AxleLength)"
    shaft = disc("AxleShaft", "WheelAxleDia/2", start, "AxleLength")
    head = disc("AxleHead", 2.75, end, 3)
    metal = m.finish(m.join("WheelAxle", shaft, head), "M3 wheel axle", STEEL)
    if not m.assembly:
        return metal
    nut = left+"-ArmDepth-5.5 mm"
    bush("AxleNut", 3.2, nut, 3)
    bush("LeftSleeve", 2.25, nut+"+3 mm", "ArmDepth+2.5 mm-WheelBearingWidth")
    bush("LeftInnerRace", 2.3, left+"-WheelBearingWidth", "WheelBearingWidth", "WheelAxleDia/2")
    bush("LeftCollar", 2.25, left, "-RimWidth/2-"+left)
    bush("RightCollar", 2.25, "DriveEnd-RimWidth/2", right+"-DriveEnd+RimWidth/2")
    bush("RightInnerRace", 2.3, right, "WheelBearingWidth", "WheelAxleDia/2")
    bush("RightSleeve", 2.25, right+"+WheelBearingWidth", 4)


def wheel(m):
    def disc(name, r, y, length, x=0, z=0):
        return m.cyl(name, r, length, z, x, y, True)
    wheel_design["build"](m)
    wheel_design["trim"](m)

    tire = disc("Tread", "TireDiameter/2", "-WheelWidth/2", "WheelWidth")
    tire = m.fillet("TireShoulders", tire, 3., (2, 3))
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


GROUPS = ("Frame", "Carrier", "Rolling", "ServoDrive", "Rotor", "Chassis")


def hinge(m, joints, name, first, second, anchor, axis=None):
    joint = joints.newObject("App::FeaturePython", name)
    JointObject.Joint(joint, JointObject.JointTypes.index("Revolute"))
    JointObject.ViewProviderJoint(joint.ViewObject)
    joint.Detach1 = joint.Detach2 = True
    joint.Reference1, joint.Reference2 = (first, ["", ""]), (second, ["", ""])
    m.expr(joint, "Placement1", "placement(vector("+anchor+");rotation(vector(1;0;0);"+
           ("-90 deg" if axis == "y" else "90 deg" if axis == "-y" else "0 deg")+"))")
    if axis == "y":
        joint.Placement2 = App.Placement(V(), App.Rotation(V(1, 0, 0), -90))
    joint.Visibility = False
    return joint


def suspension(m, assy, joints):
    # The grounded chassis supplies the joint reference at the upper arm bore.
    chassis = assy.newObject("App::Part", "Chassis")
    fixed = assy.newObject("App::Part", "Frame")
    moving = assy.newObject("App::Part", "Carrier")
    m.parent = fixed
    support(m)
    upper_arm(m)
    lower_arm(m)
    link_fastener(m, True)
    link_fastener(m, False)
    m.parent = moving
    fender(m)
    fender_mount(m)
    m.expr(chassis, "Placement", "placement(vector(0;0;AxleHeight);rotation(vector(0;1;0);-Caster)) * "
           "placement(vector(0;0;-AxleHeight);rotation(vector(0;0;1);0 deg))")
    # Conjugate the local Y rotation by the arm azimuth and pivot position.
    m.expr(fixed, "Placement", "Chassis.Placement * "
           "placement(vector(0;0;0);rotation(vector(0;0;1);ArmAzimuth+180 deg)) * "
           "placement(vector(PivotS;0;PivotZ);rotation(vector(0;1;0);Swing)) * "
           "placement(vector(-PivotS;0;-PivotZ);rotation(vector(0;0;1);-ArmAzimuth-180 deg))")
    m.expr(moving, "Placement", "Frame.Placement * placement(vector(0;0;0);rotation(vector(0;0;1);SteeringAngle))")
    m.doc.recompute()
    ground = joints.newObject("App::FeaturePython", "Ground")
    JointObject.GroundedJoint(ground, chassis)
    JointObject.ViewProviderGroundedJoint(ground.ViewObject)
    ground.Visibility = False
    joint = hinge(m, joints, "SuspensionJoint", chassis, fixed, "0;0;0")
    for end in ("Placement1", "Placement2"):
        m.expr(joint, end, "placement(vector(0;0;0);rotation(vector(0;0;1);ArmAzimuth+180 deg)) * "
               "placement(vector(PivotS;0;PivotZ);rotation(vector(1;0;0);-90 deg))")
    hinge(m, joints, "SteeringJoint", fixed, moving, "0;0;0")
    joints.Visibility = False
    return moving


def swing_assembly(m):
    assy = m.doc.addObject("Assembly::AssemblyObject", "Assembly")
    joints = assy.newObject("Assembly::JointGroup", "Joints")
    suspension(m, assy, joints)
    return assy


def assembly(m):
    assy = m.doc.addObject("Assembly::AssemblyObject", "Assembly")
    joints = assy.newObject("Assembly::JointGroup", "Joints")
    moving = suspension(m, assy, joints)
    rolling, output, rotor = [assy.newObject("App::Part", name) for name in GROUPS[2:5]]
    m.parent = m.doc.Frame
    fixture(m)
    m.parent = moving
    left(m)
    fairing(m)
    insert(m)
    right(m)
    servo_seat(m)
    cover(m)
    servo(m)
    carrier_fittings(m)
    shroud(m)
    bearing_seats(m)
    motor(m)
    m.parent = rotor
    wheel_design["pinion"](m)
    m.parent = output
    servo_drive(m)
    m.parent = rolling
    axle(m)
    wheel(m)
    m.expr(rolling, "Placement", "Carrier.Placement * placement(vector(AxleX;-KingY;AxleHeight);"
           "rotation(vector(0;1;0);Roll-MotorAngle))")
    m.expr(output, "Placement", "Carrier.Placement * placement(vector(0;-Spacing;ServoZ);"
           "rotation(vector(0;0;1);SteeringAngle*Ratio))")
    m.expr(rotor, "Placement", "Carrier.Placement * placement(vector(MotorX;RotorFaceY;MotorZ);"
           "rotation(vector(1;0;0);90 deg)) * placement(vector(0;0;0);"
           "rotation(vector(0;0;1);MotorAngle+180 deg+180 deg/DriveTeeth+Roll*DriveRatio))")
    m.doc.recompute()
    hinge(m, joints, "WheelJoint", moving, rolling, "AxleX;-KingY;AxleHeight", "y")
    hinge(m, joints, "ServoJoint", moving, output, "0;-Spacing;ServoZ")
    hinge(m, joints, "MotorJoint", moving, rotor, "MotorX;RotorFaceY;MotorZ", "-y")
    joints.Visibility = False
    return assy


def check_doc(doc, title):
    doc.recompute()
    bad = [(o.Name, o.getStatusString()) for o in doc.Objects if not o.isValid()]
    assert not bad, bad
    parts = [o for o in doc.Objects if o.Visibility and hasattr(o, "Shape") and o.TypeId.startswith("Part::")]
    assert len(parts) == {ASM: 68, SWING: 9, MOTOR: 2, SERVO: 2}.get(title, 1), [o.Name for o in parts]
    for obj in parts:
        assert obj.Shape.isValid() and len(obj.Shape.Solids) == 1 and obj.Shape.Volume > 0, obj.Name
    if title == RIM:
        wheel_design["verify"](doc, parts[0])
    if title == LARGE:
        box = parts[0].Shape.optimalBoundingBox(False)
        assert abs(box.XLength-doc.Dimensions.SectorWidth.Value) < 1e-5
        assert box.YMin < -doc.Dimensions.GearRadius.Value
    return parts


def fit_strip(m):
    """Three through sockets for checking the SG90 and the actual printer."""
    plate = Part.makeBox(27, 9, 2.3, V(-13.5, -4.5, 0))
    plate = plate.cut(Part.makeCylinder(1.2, 4, V(-13.5, 0, -1)))
    pinion_gap = m.doc.Dimensions.SplineGap.Value
    for x, gap in zip((-9, 0, 9), SPLINE_TEST_GAPS):
        # Keep the test sizes fixed when the selected gap is applied to the pinion.
        delta = gap - pinion_gap
        points = []
        for vertex in m.doc.SocketProfile.Nodes:
            p = V(vertex)
            points.append(p * (1 + delta / p.Length) + V(x, 0, -1))
        wire = Part.makePolygon(points + [points[0]])
        plate = plate.cut(Part.Face(wire).extrude(V(0, 0, 4)))
    print("SG90 fit strip radial clearances (mm)", *SPLINE_TEST_GAPS)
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


def part_directory(output, title):
    # A separate trial build remains self-contained.
    if output == HERE:
        if title in (RIM, TRIM):
            return REAR
        if title in (FORK, FENDER, UPPER, LOWER, MOUNT, SWING):
            return HERE.parent / "swing_arm"
    return output


def part_path(output, title):
    name = ASM if title == SWING and output == HERE else title
    return part_directory(output, title) / (name+".FCStd")


def main(output_dir=HERE, overrides=None, titles=None):
    """Build into a temporary folder before replacing validated documents."""
    values = overrides or {}
    keys = {k for group in [SUPPORT, CASE, PAIR, SPLINE, PINION, GEAR, CABLE, DRIVE, TRUSS, MOTION, YOKE, ARM, WING]
            for k, value, _ in group if not str(value).startswith("=")}
    if set(values) - keys:
        raise ValueError(set(values) - keys)
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    jobs = {UPPER: upper_arm, LOWER: lower_arm, SWING: swing_assembly, AXLE: axle, MOUNT: fender_mount,
            FENDER: fender, PANEL: fairing, INLAY: insert, TRIM: wheel_design["trim"],
            SHROUD: shroud, LEFT: left, RIGHT: right, FORK: support, INSERT: servo_seat, COVER: cover, SERVO: servo,
            SMALL: lambda m: gear(m, True), LARGE: lambda m: gear(m, False), MOTOR: motor,
            DRIVER: wheel_design["pinion"], RIM: wheel_design["build"], ASM: assembly}
    if titles is not None:
        jobs = {title: jobs[title] for title in titles}

    targets = {part_path(output, title) for title in jobs}
    if any(d.FileName and Path(d.FileName).resolve() in targets for d in App.listDocuments().values()):
        raise RuntimeError("Close the existing design documents before regeneration")
    with TemporaryDirectory() as temp:
        files = []
        for title, build in jobs.items():
            model = Model(title, values)
            path = Path(temp) / (title + ".FCStd")
            try:
                print("Generating", title, flush=True)
                obj = build(model)
                check_doc(model.doc, title)
                view = Gui.activeDocument().activeView()
                yaw = 66 if title in (ASM, LEFT, RIGHT) else 30
                tilt = 67 if title in (ASM, LEFT, RIGHT) else 36
                if title == RIM:
                    tilt = 30
                if title == SMALL:
                    tilt = 152  # Show the splined underside on opening.
                view.setCameraOrientation(App.Rotation(V(0, 0, 1), yaw) * App.Rotation(V(1, 0, 0), tilt))
                view.fitAll()
                model.doc.saveAs(str(path))
                files.append(path)
                if title == RIM:
                    step = path.with_suffix(".step")
                    Part.export([obj], str(step))
                    step.write_bytes(re.sub(rb"[ \t]+(?=\r?\n)", b"", step.read_bytes()))
                    exchange = Part.read(str(step))
                    assert exchange.isValid() and len(exchange.Solids) == 1
                    assert abs(exchange.Volume-obj.Shape.Volume) < 1e-3
                    files.append(step)
                if title not in (ASM, SWING, SERVO, MOTOR, AXLE):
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
            destination = part_path(output, path.stem).with_suffix(path.suffix)
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(path, destination)


if __name__ == "__main__":
    main()
