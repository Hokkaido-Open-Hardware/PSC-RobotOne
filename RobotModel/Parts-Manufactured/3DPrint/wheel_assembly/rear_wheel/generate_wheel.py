"""FreeCAD GUI. The assembly and standalone wheel share the same features."""
import os
from pathlib import Path
import re
import runpy

import FreeCAD as App
import InvoluteGearFeature
import Part

HERE = Path(__file__).resolve().parent
SPEC = dict(re.findall(r"^(\w+)\s*=\s*([\d.]+) mm", (HERE / "wheel_spec.txt")
                       .read_text(encoding="utf8"), re.M))
DRIVE = [(key.replace("_", ""), float(value), "rear_wheel/wheel_spec.txt")
         for key, value in SPEC.items() if key != "Wheel_Bore"] + [
    ("WheelAxleDia", 3, "ホイール軸径"),
    ("WheelBoreGap", float(SPEC["Wheel_Bore"])-3, "ホイール軸穴の直径差"),
    ("WheelBore", "=WheelAxleDia+WheelBoreGap", "ホイール通し穴"),
    ("TrimWidth", 1.8, "水色リムリング幅"),
    ("TrimDepth", 1.2, "リムリング座深さ"),
    ("TrimFit", .12, "リムリング半径方向の逃げ"),
    ("TrimRadius", "=(RimOuterDiameter+RimInnerDiameter)/4", "リムリングの中心半径"),
    ("WheelTeeth", "38", "被駆動歯数"),
    ("DriveTeeth", "22", "駆動歯数"),
    ("DrivePressure", "20 deg", "駆動側圧力角"),
    ("DriveAdjust", 0, "駆動中心距離の補正"),
    ("DriveSpacing", "=DriveModule*(WheelTeeth+DriveTeeth)/2+DriveAdjust", "駆動中心距離"),
    ("DriveRatio", "=WheelTeeth/DriveTeeth", "駆動減速比"),
    ("DriveEnd", "=RimWidth+DriveGap+DriveWidth", "歯車端面"),
    ("RotorPCD", 12, "ローター取付PCD"),
    ("RotorHoleDiameter", 2.3, "M2通し"),
    ("NeckLength", 3.5, "カバーを通る駆動ボス長"),
    ("NeckDia", 18, "駆動ボス径"),
    ("PinionWeb", 7.4, "ピニオン座面残厚"),
    ("BossHole", 8.6, "ローターのボス逃げ"),
]


def teeth(m, name, count, width):
    profile = InvoluteGearFeature.makeInvoluteGear(name+"Profile")
    if m.assembly:
        m.parent.addObject(profile)
    profile.Visibility = False
    m.expr(profile, "NumberOfTeeth", count)
    m.expr(profile, "Modules", "DriveModule")
    m.expr(profile, "PressureAngle", "DrivePressure")
    m.expr(profile, "ProfileShiftCoefficient", "-DriveBacklash/(4*DriveModule*tan(DrivePressure))")
    m.expr(profile, "AddendumCoefficient", "1-ProfileShiftCoefficient")
    m.expr(profile, "DedendumCoefficient", "1.25+ProfileShiftCoefficient")
    profile.RootFilletCoefficient = .25
    profile.HighPrecision = True
    gear = m.new("Extrusion", name+"Teeth")
    gear.Base, gear.Dir, gear.Solid = profile, App.Vector(0, 0, 1), True
    m.expr(gear, "LengthFwd", width)
    limit = m.cyl("TipCircle", f"DriveModule*({count}/2+1)", width+"+2 mm", -1)
    return m.op("Common", name+"Tips", gear, limit)


def rim_band(m, recess):
    edge = "TrimWidth/2"+("+TrimFit" if recess else "")
    z = -1 if recess else 0
    band = m.cyl("BandOutside", "TrimRadius+("+edge+")", "TrimDepth+"+("1 mm" if recess else "0.2 mm"), z)
    return m.cut("Ring", band, m.cyl("BandInside", "TrimRadius-("+edge+")", "TrimDepth+4 mm", -2))


def trim(m):
    band = rim_band(m, False)
    if m.assembly:
        m.locate(band, 0, "-RimWidth/2-0.2 mm", 0, True)
    return m.finish(band, "Wheel trim", "45c9ff")


def build(m):
    rim = m.cut("Barrel", m.cyl("Drum", "RimOuterDiameter/2", "RimWidth", 0),
                m.cyl("Bore", "RimInnerDiameter/2", "RimWidth+2 mm", -1))
    rim = m.cut("TrimSeat", rim, rim_band(m, True))
    z = "RimWidth/2+WheelOffset"
    web = m.cyl("Disk", "RimInnerDiameter/2+1 mm", "WebThickness", z)
    for angle in range(0, 360, 60):
        x = f"WindowPCD/2*cos({angle} deg)"
        y = f"WindowPCD/2*sin({angle} deg)"
        web = m.cut("Window", web, m.cyl("Port", "WindowDiameter/2", "WebThickness+2 mm", z+"-1 mm", x, y))
    gear = teeth(m, "Driven", "WheelTeeth", "DriveWidth")
    m.locate(gear, 0, 0, "RimWidth+DriveGap")
    hub = m.cyl("Journal", 9, "RimWidth+DriveGap", 0)
    cone = m.new("Cone", "WebGusset")
    cone.Radius1, cone.Radius2 = 9, 16
    m.expr(cone, "Height", "RimWidth/2+DriveGap-WheelOffset-WebThickness")
    m.locate(cone, 0, 0, z+"+WebThickness")
    part = m.join("GearedRim", rim, web, hub, cone, gear)
    part = m.cut("WheelHub", part, m.cyl("AxleFit", "WheelBore/2", "DriveEnd+2 mm", -1))
    if m.assembly:
        m.locate(part, 0, "-RimWidth/2", 0, True)
    return m.finish(part, "Wheel", "414b60")


def pinion(m):
    width = "DriveWidth+1 mm"
    part = teeth(m, "Driver", "DriveTeeth", width)
    # The neck crosses the front wall of the stationary motor cover.
    m.locate(part, 0, 0, "NeckLength")
    part = m.join("PinionBody", part, m.cyl("DriverNeck", "NeckDia/2", "NeckLength", 0))
    width += "+NeckLength"
    # Blind pocket hides the rotor boss. The tooth roots overlap the cover aperture.
    part = m.cut("BossRelief", part, m.cyl("SpigotPocket", "BossHole/2", 3, -1))
    for angle in range(0, 360, 120):
        x = f"RotorPCD/2*cos({angle} deg)"
        y = f"RotorPCD/2*sin({angle} deg)"
        part = m.cut("BoltPattern", part,
                     m.cyl("BoltBore", "RotorHoleDiameter/2", width+"+2 mm", -1, x, y),
                     m.cyl("HeadSeat", 2.3, width, "PinionWeb", x, y))
    return m.finish(part, "Drive_Pinion", "52617b")


def verify(doc, part):
    d = doc.Dimensions
    shape = part.Shape
    bounds = shape.optimalBoundingBox(False)
    assert abs(bounds.ZMin) < 1e-5 and abs(bounds.ZMax-d.DriveEnd.Value) < 1e-5
    assert abs(bounds.XLength-d.RimOuterDiameter.Value) < 1e-5
    center = App.Vector(0, 0, d.DriveEnd.Value-d.DriveWidth.Value/2)
    pitch = Part.makeCircle(d.WheelTeeth*d.DriveModule.Value/2, center)
    assert len(pitch.section(shape).Vertexes) == 2*d.WheelTeeth
    assert len(shape.Solids) == 1 and shape.isValid()


def main():
    out = Path(os.environ.get("WHEEL_OUTPUT", HERE)).resolve()
    module = runpy.run_path(str(HERE.parent/"steering_knuckle"/"generate_knuckle.py"))
    module["main"](out, titles=["wheel", "wheel_trim"])


if __name__ == "__main__":
    main()
