"""Regression checks for the nominal design. Run in the FreeCAD GUI."""
import itertools
import math
from pathlib import Path
import runpy

import FreeCAD as App
import Mesh
import Part
import numpy as np
import shapely as sh

HERE = Path(__file__).resolve().parent
V = App.Vector


def base_face(path):
    mesh = Mesh.Mesh(str(path))
    assert mesh.isSolid() and mesh.countComponents() == 1
    assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
    assert not mesh.hasNonUniformOrientedFacets()
    pts, facets = mesh.Topology
    triangles = np.asarray([tuple(p) for p in pts])[facets, :]
    plane = triangles[(triangles[:, :, 2] == 0).all(axis=1), :, :2]
    face = sh.coverage_union_all(sh.polygons(plane))
    assert face.is_valid and face.geom_type == "Polygon"
    return face


def check_teeth(ring, center_x, gap):
    xy = np.asarray(ring.coords)[:-1] - [center_x, 0]
    radii = np.linalg.norm(xy, axis=1)
    assert len(radii) == 84
    assert np.allclose(np.sort(radii), np.repeat([2.05+gap, 2.30+gap], 42), atol=1e-5)
    assert np.count_nonzero(np.diff(np.r_[radii, radii[0]] > 2.175+gap)) == 42


def outline(path, pitch, count):
    face = base_face(path)
    if count == 18:
        socket, = face.interiors
        check_teeth(socket, 0, .06)
    xy = np.asarray(face.exterior.coords)
    r = np.linalg.norm(xy, axis=1)
    assert np.allclose([r.min(), r.max()], [pitch-1.25, pitch+1], atol=.0001)
    crossings = np.flatnonzero(np.diff(r > pitch))
    assert len(crossings) == count * 2
    # Interpolate the flanks on the pitch circle and average the tooth widths.
    t = (pitch-r[crossings])/(r[crossings+1]-r[crossings])
    p = xy[crossings] + t[:, None] * (xy[crossings+1]-xy[crossings])
    angles = np.sort(np.arctan2(p[:, 1], p[:, 0]))
    arcs = pitch*np.diff(np.r_[angles, angles[0]+2*math.pi])
    width = arcs[arcs < math.pi/2]
    assert len(width) == count and np.allclose(width, math.pi/2-.1, atol=.003)
    print(path.name, "root, tip, pitch thickness", r.min(), r.max(), width.mean())
    return xy


def rotate(xy, degrees):
    a = math.radians(degrees)
    c, s = math.cos(a), math.sin(a)
    return xy @ np.array([[c, s], [-s, c]])


def mesh_sweep(folder):
    strip = base_face(folder/"SG90_Spline_Test.stl")
    rings = sorted(strip.interiors, key=lambda ring: ring.centroid.x)
    assert len(rings) == 3
    for x, gap, ring in zip((-9, 0, 9), (.03, .06, .10), rings):
        check_teeth(ring, x, gap)
    gear = sh.Polygon(outline(folder/"Steering_Gear.stl", 19, 38))
    pinion = outline(folder/"Steering_Pinion.stl", 9, 18)
    expanded = gear.buffer(.06)
    sh.prepare(expanded)
    sh.prepare(gear)
    # The servo rotates with the carrier. Add orbital rotation to relative spin.
    for servo in np.linspace(-90, 90, 901):
        steer = servo*18/38
        center = rotate(np.array([0, -28]), steer)
        teeth = sh.Polygon(rotate(pinion, steer+servo)+center)
        assert not sh.intersects(expanded, teeth), servo
    for offset in [-.5, .5]:
        for servo in np.linspace(0, 20, 401):
            steer = servo*18/38
            center = rotate(np.array([0, -28]), steer)
            teeth = sh.Polygon(rotate(pinion, steer+servo+offset)+center)
            assert not sh.intersects(gear, teeth), (servo, offset)
    print("901 centered poses + 802 flank poses passed")


def mounting(obj, low, high, bore, opening, axle_z=24):
    circles = [e.Curve for e in obj.Shape.Edges if isinstance(e.Curve, Part.Circle)]
    def check_arc(x, y, diameter):
        assert any((c.Center-V(x, y, axle_z)).Length < 1e-6 and abs(c.Radius*2-diameter) < 1e-6
                   for c in circles), (x, y, diameter)
    check_arc(0, -20, opening)
    for sign in (-1, 1):
        for pitch in (low, high):
            x = sign*pitch/2
            check_arc(x, -20, bore)
            check_arc(x, -26, 7)
        for pitch in (low, 20, high):
            x = sign*pitch/2
            for radius, length in ((3.25, 34), (1.5, 41)):
                tool = Part.makeCylinder(radius, length, V(x, -60, axle_z), V(0, 1, 0))
                assert abs(obj.Shape.common(tool).Volume) < 1e-6
    assert obj.Shape.isValid() and len(obj.Shape.Solids) == 1

    # Within the 31 mm seat only the shaft hole and two mounting slots may
    # remove material. Check both the nominal and the shifted axle height.
    seat = Part.makeCylinder(15.5, 2, V(0, -22, axle_z), V(0, 1, 0))
    slot_area = math.pi*(bore/2)**2 + bore*(high-low)/2
    area = math.pi*(15.5**2-(opening/2)**2) - 2*slot_area
    assert abs(obj.Shape.common(seat).Volume - 2*area) < 1e-5


def check_face_trusses(arm):
    # Check the actual pocket floors on both sides of the finished post.
    rows = [(3.6, 17.2, -34.2, 5), (30.6, 38, -34.2, 5), (40.5, 58.5, -35.7, 5),
            (3.6, 38.1, -21.8, 13), (40.5, 53.5, -20.3, 5)]
    planes = [(f, f.optimalBoundingBox(False)) for f in arm.Shape.Faces
              if isinstance(f.Surface, Part.Plane)]
    for bottom, top, y, count in rows:
        floors = [face for face, bb in planes
                  if bb.YLength < 1e-5 and abs(bb.YMin-y) < 1e-5
                  and bottom-1e-5 <= bb.ZMin and bb.ZMax <= top+1e-5]
        assert len(floors) == count, (bottom, y, len(floors))
        centers = sorted(f.CenterOfMass.x for f in floors)
        assert np.allclose(centers, -np.array(centers[::-1]), atol=1e-5)
    # The uninterrupted 1 mm skin between the upper pockets and servo well.
    for y in (-35.7, -21.3):
        skin = Part.makeBox(24.7, 1, 18, V(-17.55, y, 40.5))
        assert abs(arm.Shape.common(skin).Volume-skin.Volume) < 1e-5
    print("15 rear and 18 tire-side truss pockets and both 1 mm servo walls passed")


def check_arm(doc, arm):
    bb = arm.Shape.optimalBoundingBox(False)
    assert np.allclose([bb.XLength, bb.YLength, bb.ZLength], [50, 66, 78.4])
    for x in (-19, 19):
        pilot = Part.makeCylinder(.8, 8, V(x, -18, 70.4))
        assert abs(arm.Shape.common(pilot).Volume) < 1e-6
    # Keep both tip circles clear of the shell for all tooth phases.
    for y, radius in ((0, 20), (-28, 10)):
        sweep = Part.makeCylinder(radius, 8, V(0, y, 69.7))
        assert abs(arm.Shape.common(sweep).Volume) < 1e-6
    mounting(arm, 19, 23, 3.2, 10)
    check_face_trusses(arm)
    # The old side exit is closed. The vertical duct passes through the shoulder.
    assert arm.Shape.isInside(V(23, -28, 47.55), 1e-6, False)
    duct = Part.makeBox(4, 8, 40, V(13.5, -32, 45))
    assert abs(arm.Shape.common(duct).Volume) < 1e-6
    for x in (-19.1, 8.7):
        driver = Part.makeCylinder(2., 30, V(x, -28, 61))
        assert arm.Shape.common(driver).Volume < 1e-6
    for key, value in (("MountPitchMin", 18), ("MountPitchMax", 22), ("MountBore", 3.5),
                       ("AxleBore", 9), ("TireTopGap", 6)):
        doc.Dimensions.set(doc.Dimensions.getCellFromAlias(key), f"{value} mm")
    doc.recompute()
    mounting(arm, 18, 22, 3.5, 9, axle_z=23)
    print("Through holes, tools and spreadsheet modification passed")


def check_cover(lid):
    duct = Part.makeBox(4, 8, 4, V(13.5, -32, -1))
    assert abs(lid.Shape.common(duct).Volume) < 1e-6
    bb = lid.Shape.optimalBoundingBox(False)
    assert np.allclose([bb.XLength, bb.YLength, bb.ZMin, bb.ZMax],
                       [50, 66, 0, 1.6], atol=1e-6)
    for x, y, radius in [(0, 0, 12.8), (0, -28, 2.7), (-19, -18, 1.15), (19, -18, 1.15)]:
        tool = Part.makeCylinder(radius, 4, V(x, y, -1))
        assert abs(lid.Shape.common(tool).Volume) < 1e-6


def world(obj, parent):
    shape = obj.Shape.copy()
    shape.Placement = parent.Placement * shape.Placement
    return shape


def check_motor(doc, pitch, thickness):
    fixed = doc.StatorCase.Shape.optimalBoundingBox(False)
    bell = doc.Bell.Shape.optimalBoundingBox(False)
    disk = doc.Disk.Shape.optimalBoundingBox(False)
    assert np.allclose([fixed.YMin, bell.YMin-fixed.YMax, bell.YMax-fixed.YMin,
                        disk.YMin-bell.YMax], [-20, .4, thickness, 0])
    arm = doc.getObjectsByLabel("Steering_Knuckle")[0].Shape
    stator = doc.getObjectsByLabel("Drive motor / stator")[0].Shape
    for side, x in (("L", -pitch/2), ("R", pitch/2)):
        screw = doc.getObjectsByLabel("M3 x 10 "+side)[0].Shape
        assert abs(screw.optimalBoundingBox(False).Center.x-x) < 1e-6
        for part in (arm, stator):
            assert abs(screw.common(part).Volume) < 1e-6


def check_assembly(doc, volumes):
    groups = (doc.Frame, doc.Carrier, doc.Rolling)
    parts = [(o, p) for p in groups for o in p.Group if o.Visibility]
    shapes = {o.Name: world(o, p) for o, p in parts}
    for o, p in parts:
        if o.Label in volumes:
            assert abs(o.Shape.Volume-volumes[o.Label]) < 1e-4
    for a, b in itertools.combinations(shapes, 2):
        x, y = shapes[a], shapes[b]
        if x.BoundBox.intersect(y.BoundBox):
            overlap = x.common(y).Volume
            assert abs(overlap) < 1e-6, (a, b, overlap)
    print(len(parts), "parts, pairwise volume check passed")
    check_motor(doc, 20, 25)
    lead = doc.getObjectsByLabel("Servo lead")[0]
    outlet = lead.Shape.optimalBoundingBox(False)
    assert np.allclose([outlet.XMax, outlet.ZMax], [16.25, 90])
    assert lead.Shape.isInside(V(15.5, -28, 80), 1e-6, False)
    pinion = doc.getObjectsByLabel("Steering_Pinion")[0]
    spindle = doc.getObjectsByLabel("Output")[0]
    # Half a spline pitch must be blocked, unlike a plain cylindrical bore.
    misaligned = shapes[spindle.Name].copy()
    misaligned.rotate(V(0, -28, 0), V(0, 0, 1), 180/21)
    assert misaligned.common(shapes[pinion.Name]).Volume > 1
    print("21T SG90 spline engages and blocks half-pitch rotation")
    fixed = doc.getObjectsByLabel("Steering_Gear")[0]
    arm = doc.getObjectsByLabel("Steering_Knuckle")[0]
    tire = doc.getObjectsByLabel("Radial tire")[0]
    lid = doc.getObjectsByLabel("Steering_Cover")[0]
    pad = doc.getObjectsByLabel("Frame interface")[0]
    cover = shapes[lid.Name]
    bb = cover.optimalBoundingBox(False)
    assert np.allclose([bb.ZMin, bb.ZMax], [78.4, 80])
    assert abs(cover.distToShape(shapes[pad.Name])[0] - 1.5) < 1e-5
    assert abs(cover.distToShape(shapes[fixed.Name])[0] - .7) < 1e-5
    assert abs(cover.distToShape(shapes[pinion.Name])[0] - .7) < 1e-5
    for x in (-19, 19):
        driver = Part.makeCylinder(2, 25, V(x, -18, 81.5))
        assert abs(driver.common(shapes[pad.Name]).Volume) < 1e-6
    print("Cover seating, tool access and running clearances passed")
    # The uncut tread blank encloses the tire at every roll angle. Its rounded
    # shoulders matter near the inside fillet between the post and the tray.
    envelope = world(doc.Shoulders, doc.Rolling)
    pin = doc.getObjectsByLabel("M3 kingpin")[0]
    assert np.allclose([doc.Dimensions.TireTopGap.Value, doc.Dimensions.SideGap.Value,
                        doc.Dimensions.FloorZ.Value, envelope.optimalBoundingBox(False).ZMax],
                       [5, 6.5, 62, 57])
    for obj, gap in ((arm, 5), (pin, 2.8)):
        for surface in (envelope, shapes[tire.Name]):
            distance = shapes[obj.Name].distToShape(surface)[0]
            assert abs(distance-gap) < 1e-5, (obj.Label, distance)
        print(obj.Label, "tire clearance (mm)", distance)
    assert np.allclose([doc.LowerOuter.Shape.BoundBox.ZMin, doc.UpperOuter.Shape.BoundBox.ZMax,
                        doc.Spacer.Shape.BoundBox.ZLength], [62, 69, 1])
    for steer, roll in [(-90*18/38, -180), (-40, 17), (0, 0), (40, 90), (90*18/38, 360)]:
        doc.Dimensions.set("B2", f"={steer} deg")
        doc.Dimensions.set("B3", f"={roll} deg")
        doc.recompute()
        assert doc.Assembly.solve() == 0
        doc.recompute()
        assert all(o.isValid() for o in doc.Objects)
        yaw = App.Rotation(V(0, 0, 1), steer)
        spin = App.Rotation(V(0, 1, 0), roll)
        assert doc.Carrier.Placement.Rotation.isSame(yaw, 1e-6)
        assert doc.Rolling.Placement.Rotation.isSame(yaw*spin, 1e-6)
        assert (doc.Rolling.Placement.Base-V(0, 0, 24)).Length < 1e-6
        assert pinion.Placement.Rotation.isSame(App.Rotation(V(0, 0, 1), steer*38/18), 1e-6)
        assert spindle.Placement.Rotation.isSame(pinion.Placement.Rotation, 1e-6)
        small = world(pinion, doc.Carrier)
        assert abs(small.common(world(spindle, doc.Carrier)).Volume) < 1e-6
        large = world(fixed, doc.Frame)
        assert (small.Placement.Base-yaw.multVec(V(0, -28, 69.7))).Length < 1e-6
        assert (large.Placement.Base-V(0, 0, 69.7)).Length < 1e-6
        assert abs(small.common(large).Volume) < 1e-6
        moving_lid = world(lid, doc.Carrier)
        assert abs(moving_lid.common(large).Volume) < 1e-6
        assert abs(moving_lid.common(shapes[pad.Name]).Volume) < 1e-6
        cable = world(lead, doc.Carrier)
        assert cable.distToShape(shapes[pad.Name])[0] > 6
        assert cable.distToShape(small)[0] > 4
        print("Joint solve and gear clearance passed", steer, roll)
    for pitch, thickness in ((19, 24.25), (23, 25)):
        for key, value in (("MountPitch", pitch), ("MotorThickness", thickness)):
            doc.Dimensions.set(doc.Dimensions.getCellFromAlias(key), f"{value} mm")
        doc.recompute()
        assert all(o.isValid() for o in doc.Objects)
        check_motor(doc, pitch, thickness)
    print("Motor faces, pitch limits and top lead outlet passed")


def main(folder=HERE):
    folder = Path(folder)
    check = runpy.run_path(str(HERE/"generate_knuckle.py"))["check_doc"]
    mesh_sweep(folder)
    volumes = {}
    for title in ("Steering_Knuckle", "Steering_Cover", "SG90", "Steering_Pinion", "Steering_Gear", "Assembly"):
        path = (folder / (title+".FCStd")).resolve()
        if any(d.FileName and Path(d.FileName).resolve() == path for d in App.listDocuments().values()):
            raise RuntimeError(f"Close {title} before verification")
        doc = App.openDocument(str(path))
        try:
            parts = check(doc, title)
            if title == "Assembly":
                check_assembly(doc, volumes)
            else:
                volumes.update({o.Label: o.Shape.Volume for o in parts})
                if title == "Steering_Pinion":
                    assert abs(doc.Socket.Shape.optimalBoundingBox(False).ZMax - 2.3) < 1e-6
                    gap_cell = doc.Dimensions.getCellFromAlias("SplineGap")
                    doc.Dimensions.set(gap_cell, "0.10 mm")
                    doc.recompute()
                    assert parts[0].Shape.isValid() and parts[0].Shape.Volume < volumes[title]
                    assert abs(max(p.Length for p in doc.SocketProfile.Nodes) - 2.4) < 1e-6
                elif title == "Steering_Knuckle":
                    check_arm(doc, parts[0])
                elif title == "Steering_Cover":
                    check_cover(parts[0])
        finally:
            App.closeDocument(doc.Name)


if __name__ == "__main__":
    main()
