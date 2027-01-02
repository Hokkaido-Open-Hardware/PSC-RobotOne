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


def base_face(path, z=0):
    mesh = Mesh.Mesh(str(path))
    assert mesh.isSolid() and mesh.countComponents() == 1
    assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
    assert not mesh.hasNonUniformOrientedFacets()
    pts, facets = mesh.Topology
    triangles = np.asarray([tuple(p) for p in pts])[facets, :]
    plane = triangles[(triangles[:, :, 2] == z).all(axis=1), :, :2]
    face = sh.coverage_union_all(sh.polygons(plane))
    assert face.is_valid and face.geom_type == "Polygon"
    return face


def check_teeth(ring, center_x, gap):
    xy = np.asarray(ring.coords)[:-1] - [center_x, 0]
    radii = np.linalg.norm(xy, axis=1)
    assert len(radii) == 84
    assert np.allclose(np.sort(radii), np.repeat([2.05+gap, 2.30+gap], 42), atol=1e-5)
    assert np.count_nonzero(np.diff(np.r_[radii, radii[0]] > 2.175+gap)) == 42


def rotate(xy, degrees):
    a = math.radians(degrees)
    c, s = math.cos(a), math.sin(a)
    return xy @ np.array([[c, s], [-s, c]])


def mesh_sweep(folder, rear):
    strip = base_face(folder/"SG90_Spline_Test.stl")
    rings = sorted(strip.interiors, key=lambda ring: ring.centroid.x)
    assert len(rings) == 3
    for x, gap, ring in zip((-9, 0, 9), (.15, .25, .35), rings):
        check_teeth(ring, x, gap)
    pinion = base_face(folder/"Steering_Pinion.stl")
    check_teeth(pinion.interiors[0], 0, .15)
    # Match the entire socket outline to the tested hole nearest the notch.
    smallest = sh.LinearRing(np.asarray(rings[0].coords) + [9, 0])
    assert sh.hausdorff_distance(pinion.interiors[0], smallest) < 1e-5
    sector = base_face(folder/"Steering_Gear.stl")
    wheel = base_face(rear/"wheel.stl", 34)
    drive = base_face(folder/"Drive_Pinion.stl", 10.5)
    assert np.allclose(sector.bounds, [-30, -35, 30, 13], atol=.001)
    for face, pitch in ((pinion, 19), (wheel, 19), (drive, 11)):
        xy = np.asarray(face.exterior.coords)
        r = np.linalg.norm(xy, axis=1)
        assert np.allclose([r.min(), r.max()], [pitch-1.25, pitch+1], atol=.001)
        assert np.count_nonzero(np.diff(r > pitch)) == 4*pitch
    # Check the full printed outlines, including the clipped ends of the sector.
    fixed = sh.Polygon(sector.exterior).buffer(.06)
    sh.prepare(fixed)
    xy = np.asarray(pinion.exterior.coords)
    for steer in np.linspace(-47, 47, 941):
        center = rotate(np.array([0, -53]), steer)
        moving = sh.Polygon(rotate(xy, steer*(1+68/38))+center)
        assert not sh.intersects(fixed, moving), steer
        assert sh.dwithin(fixed, moving, .06), steer
    # Use axes through the pitch point. An external pair turns in opposite directions.
    big, small = [np.asarray(face.exterior.coords) for face in (wheel, drive)]
    for roll in np.linspace(0, 360, 721):
        rim = sh.Polygon(rotate(big, roll))
        driver = sh.Polygon(rotate(small, 180+180/22-roll*38/22)+[30, 0])
        assert not sh.dwithin(rim, driver, .06), roll
        assert sh.dwithin(rim, driver, .12), roll
    print("STL tooth counts, spline fit, 941 steering and 721 drive poses passed")


def validate_part(doc, title, parts):
    d = doc.Dimensions
    shape = parts[0].Shape

    def edit(key, value):
        d.set(d.getCellFromAlias(key), value)

    def mounting(low, high, bore, opening):
        assert parts[0].Shape.isValid()
        arcs = [e.Curve for e in parts[0].Shape.Edges if isinstance(e.Curve, Part.Circle)]
        def circle(x, dia):
            assert any((c.Center-V(x, d.MotorY.Value, d.MotorZ.Value)).Length < 1e-5
                       and abs(c.Radius*2-dia) < 1e-5 for c in arcs), (x, dia)
        circle(d.MotorX.Value, opening)
        for side in (-1, 1):
            for pitch in (low, high):
                x = d.MotorX.Value+side*pitch/2
                circle(x, bore)
                for r, y in ((3.1, 27.5), (1.5, 20.5)):
                    tool = Part.makeCylinder(r, 35, V(x, y, d.MotorZ.Value), V(0, 1, 0))
                    assert abs(parts[0].Shape.common(tool).Volume) < 1e-6

    if title in ("Swing_Arm_Upper", "Swing_Arm_Lower"):
        cells = doc.ArmCells.Links
        assert len(cells) == 7
        minimum = min(a.Shape.distToShape(b.Shape)[0] for a, b in zip(cells, cells[1:]))
        assert minimum > .9, (title, minimum)
        # Measure the remaining section through every pocket in the original
        # arm. The lower arm's two sloping faces are cut along local Y.
        upper = title == "Swing_Arm_Upper"
        cut = doc.RailPockets if upper else doc.BracePockets
        assert cut.TypeId == "Part::Cut"
        assert cut.Base.Name.startswith("PivotRail" if upper else "Diagonal")
        depth = d.ArmPocketDepth.Value if upper else d.BracePocketDepth.Value
        assert np.isclose(depth, 1.2 if upper else 1)
        direction = V(0, 0, 20) if upper else V(0, 60, 0)
        # arm_bore rotates the pocketed rail into the assembly frame.
        local_cut = cut.Shape.copy()
        local_cut.Placement = cut.Placement.inverse()*local_cut.Placement
        for cell in cells:
            center = cell.Shape.Solids[0].CenterOfMass
            probe = Part.makeLine(center-direction, center+direction)
            before = cut.Base.Shape.common(probe)
            after = local_cut.common(probe)
            assert len(after.Edges) == 1
            assert abs(after.Length-(10.8 if upper else 8)) < 1e-5
            shift = (after.Edges[0].CenterOfMass-before.Edges[0].CenterOfMass).Length
            assert abs(shift-(depth/2 if upper else 0)) < 1e-5
        print(title, len(cells), "pocket sections passed")

    if title == "Steering_Carrier_Right":
        assert shape.Solids[0].CenterOfMass.x > 5
        # Check the corners on the finished plate after joining the support web.
        corners = [f.BoundBox.Center for f in shape.Faces
                   if isinstance(f.Surface, Part.Cylinder)
                   and abs(f.Surface.Radius-4) < 1e-6 and abs(f.Surface.Axis.y) > .999
                   and abs(f.BoundBox.YLength-d.RightDepth.Value) < 1e-6]
        assert len(corners) == 4
        for x, z in itertools.product((-5, 61), (26, 60)):
            assert any((c-V(x, 25, z)).Length < 1e-5 for c in corners), (x, z)
        for y, count in ((23.3, 5), (26.7, 14)):
            assert sum(abs(f.CenterOfMass.y-y) < 1e-5 for f in shape.Faces) == count
        mounting(19, 23, 3.2, 10)
        for key, value in (("MountPitchMin", 18), ("MountPitchMax", 22),
                           ("MountBore", 3.5), ("AxleBore", 9)):
            edit(key, f"{value} mm")
        doc.recompute()
        mounting(18, 22, 3.5, 9)
    elif title == "Fender":
        box = shape.optimalBoundingBox(False)
        assert np.allclose([doc.WingInside.Radius.Value, doc.WingOutside.Radius.Value,
                            box.YLength, box.ZMin, box.ZLength], [38, 48, 29.4, 0, 36.0], atol=1e-6)
        # A blind pilot passes a check at the mounting face. Test the entire
        # bore, including the sloped exit on the tyre side, in CAD and STL.
        pts, faces = Mesh.Mesh(str(Path(doc.FileName).with_suffix(".stl"))).Topology
        triangles = np.asarray([tuple(p) for p in pts])[faces][:, :, :2]
        for x, y in ((-20, 4), (20, -4)):
            drill = Part.makeCylinder(.8, box.ZLength+2, V(x, y, -1))
            assert abs(shape.common(drill).Volume) < 1e-6
            assert shape.isInside(V(x+.81, y, 4.2), 1e-6, False)
            nearby = triangles[((triangles.min(axis=1) <= [x+1, y+1]) &
                                (triangles.max(axis=1) >= [x-1, y-1])).all(axis=1)]
            radius = sh.distance(sh.Point(x, y), sh.polygons(nearby)).min()
            assert .795 < radius <= .801, (x, y, radius)
            print("Fender through hole", x, y, "STL inscribed diameter", 2*radius)
        edit("TireTopGap", "6 mm")
        doc.recompute()
        assert len(parts[0].Shape.Solids) == 1 and parts[0].Shape.isValid()
        assert abs(doc.WingInside.Radius.Value-39) < 1e-6
    elif title == "Steering_Carrier_Left":
        assert abs(doc.ArchRecess.Width.Value-30) < 1e-6
        assert abs(doc.AxleHole.Placement.Base.x-15) < 1e-6
        assert abs(shape.optimalBoundingBox(False).ZMin-16) < 1e-5
        # Only the axle boss may reach below the wheel centre.
        bottom = shape.common(Part.makeBox(100, 30, 24, V(-50, -70, 0)))
        assert abs(bottom.Volume-0.5*math.pi*(16*8**2-12*3.2**2-4*4.05**2)) < 1e-4
        assert np.allclose([doc.Post.Width.Value, shape.optimalBoundingBox(False).ZMax], [16, 78.4])
        # Both servo ears can be reached before fitting the pinion.
        for x in (-19.1, 8.7):
            tool = Part.makeCylinder(2, 25, V(x, -53, 61))
            assert abs(shape.common(tool).Volume) < 1e-6
        edit("TireTopGap", "6 mm")
        doc.recompute()
        assert parts[0].Shape.isValid() and abs(doc.AxleHole.Placement.Base.z-23) < 1e-6
    elif title == "Wheel_Axle":
        assert np.allclose([doc.AxleShaft.Height.Value, doc.AxleShaft.Radius.Value], [70, 1.5])
        edit("WheelAxleDia", "3.1 mm")
        edit("AxleLength", "72 mm")
        doc.recompute()
        assert np.allclose([doc.AxleShaft.Height.Value, doc.AxleShaft.Radius.Value, d.KingpinDia.Value],
                           [72, 1.55, 3])
    elif title == "Fender_Mount":
        box = shape.optimalBoundingBox(False)
        assert np.allclose([box.XLength, box.YLength, box.ZLength], [47, 20, 1.2])
    elif title == "Kingpin_Support":
        for z in (6.3, 83):
            hole = Part.makeCylinder(1.6, 5, V(0, 0, z))
            assert abs(hole.common(shape).Volume) < 1e-6
        edit("SupportSpan", "70.7 mm")
        doc.recompute()
        assert abs(parts[0].Shape.optimalBoundingBox(False).ZMin-7.3) < 1e-5
    elif title == "Swing_Arm_Lower":
        assert len(doc.SideCutters.Shape.Solids) == 14
        edit("ArmLength", "190 mm")
        edit("BracePocketDepth", "0.8 mm")
        doc.recompute()
        assert parts[0].Shape.isValid() and len(parts[0].Shape.Solids) == 1
    elif title == "Swing_Arm_Upper":
        assert abs(shape.optimalBoundingBox(False).ZMax-95) < 1e-6
        assert np.allclose([doc.UpperArm.Length.Value, doc.UpperArm.Width.Value,
                            doc.UpperArm.Height.Value, doc.SuspensionBore.Radius.Value], [200, 35, 12, 1.6])
        # Project the STL along the pivot axis. Any material across the bore
        # reduces the diameter of the largest centred pin that can pass.
        pts, faces = Mesh.Mesh(str(Path(doc.FileName).with_suffix(".stl"))).Topology
        a = math.radians(180+d.ArmAzimuth.Value)
        profile = np.array([(p.x*math.cos(a)+p.y*math.sin(a), p.z) for p in pts])
        radius = sh.distance(sh.Point(179, 89), sh.polygons(profile[faces])).min()
        assert 1.595 < radius <= 1.601, radius
        print("M3 pivot through hole, STL inscribed diameter", 2*radius)
        hole = Part.makeCylinder(1.6, 6, V(0, 0, 89))
        assert abs(hole.common(shape).Volume) < 1e-6
        # Inspect the finished solid in the arm frame, including the transverse bore.
        for angle, length in ((30, 200), (27, 200), (33, 200), (30, 100)):
            edit("ArmPlan", f"{angle} deg")
            edit("ArmLength", f"{length} mm")
            doc.recompute()
            fork = parts[0].Shape.copy()
            assert fork.isValid() and len(fork.Solids) == 1
            rotation = App.Rotation(V(0, 0, 1), 180+d.ArmAzimuth.Value)
            fork.Placement = App.Placement(V(), rotation).inverse()*fork.Placement
            box = fork.optimalBoundingBox(False)
            assert np.allclose([box.XMin, box.XLength], [-15, length])
            tool = Part.makeCylinder(1.6, 41, V(length-21, -20.5, 89), V(0, 1, 0))
            assert abs(tool.common(fork).Volume) < 1e-6
            assert fork.isInside(V(length-21, 0, 90.61), 1e-6, False)
            plan = App.Rotation(V(0, 1, 0), -d.Caster.Value).multVec(rotation.multVec(V(-1, 0, 0)))
            assert abs(math.degrees(math.atan2(plan.y, plan.x))-angle) < 1e-6
    elif title in ("Carrier_Fairing", "Carrier_Inlay", "wheel_trim"):
        bounds = shape.optimalBoundingBox(False)
        assert abs(bounds.ZMin) < 1e-5 and bounds.ZMax <= 4.001
    elif title == "Drive_Pinion":
        assert shape.isInside(V(0, 0, 4), 1e-6, False)
        assert not shape.isInside(V(0, 0, 1), 1e-6, False)
    elif title == "Steering_Pinion":
        edit("SplineGap", "0.10 mm")
        doc.recompute()
        assert abs(max(p.Length for p in doc.SocketProfile.Nodes)-2.4) < 1e-6
    assert all(o.isValid() for o in doc.Objects), title


def steering_grid(doc):
    """Project the wheel axis for the full design grid, including bump steer."""
    d = doc.Dimensions
    limit = d.SteerLimit.Value
    span = d.SwingLimit.Value
    turn = np.deg2rad(np.linspace(-limit, limit, round(20*limit)+1))
    swing = np.linspace(-span, span, round(20*span)+1)
    axis = doc.SuspensionJoint.Placement1.Rotation.multVec(V(0, 0, 1))
    headings = []
    for angle in swing:
        r = doc.Chassis.Placement.Rotation * App.Rotation(axis, float(angle))
        # The rolling rotation leaves the local Y axis unchanged.
        x, y = r.multVec(V(1, 0, 0)), r.multVec(V(0, 1, 0))
        headings.append(np.rad2deg(np.arctan2(x.x*np.sin(turn)-y.x*np.cos(turn),
                                             y.y*np.cos(turn)-x.y*np.sin(turn))))
    headings = np.array(headings)
    assert np.all(np.diff(headings, axis=1) > 0)
    limits = headings[:, [0, -1]]
    relative = limits-headings[:, [len(turn)//2]]
    assert np.min(abs(limits)) >= 45 and np.min(abs(relative)) >= 45
    assert limit*d.Ratio <= 90
    print("Steering grid", headings.size, "min absolute/relative", np.min(abs(limits)), np.min(abs(relative)))


def check_suspension(doc):
    steering_grid(doc)
    d = doc.Dimensions
    assert doc.getObject("SuspensionPin") is None and not doc.Chassis.Group
    assert np.allclose([d.PivotDiameter.Value, doc.SuspensionBore.Radius.Value], [3, 1.6])
    pivot = doc.SuspensionJoint.Placement1.Base
    complete = doc.getObject("Rolling") is not None
    axis = doc.SuspensionJoint.Placement1.Rotation.multVec(V(0, 0, 1))
    # Gauge the M3 clearance at the joint axis without adding a shaft to the assembly.
    half_span = d.ArmBreadth.Value/2+1
    gauge = Part.makeCylinder(1.5, 2*half_span, pivot-axis*half_span, axis)
    upper = doc.getObjectsByLabel("Swing_Arm_Upper")[0].Shape
    assert abs(gauge.distToShape(upper)[0]-.1) < 1e-6
    anchor = doc.Chassis.Placement.multVec(pivot)
    for swing, angle in itertools.product((-4, 0, 4), (-47, 0, 47)):
        d.set("B5", f"={swing} deg")
        d.set("B2", f"={angle} deg")
        doc.recompute()
        assert doc.Assembly.solve() == 0
        doc.recompute()
        assert (doc.Frame.Placement.multVec(pivot)-anchor).Length < 1e-5
        rel = doc.Chassis.Placement.inverse()*doc.Frame.Placement
        assert rel.Rotation.isSame(App.Rotation(axis, swing), 1e-6)
        turn = doc.Frame.Placement.inverse()*doc.Carrier.Placement
        assert turn.Rotation.isSame(App.Rotation(V(0, 0, 1), angle), 1e-6)
        if not complete:
            continue
        normal = doc.Rolling.Placement.Rotation.multVec(V(0, 1, 0))
        heading = math.degrees(math.atan2(-normal.x, normal.y))
        camber = math.degrees(math.asin(normal.z))
        assert not angle or abs(heading) > 45
        # All wheel/arm clearances are invariant under their common swing.
        # Ground is external, so check it in chassis coordinates at each stop.
        ground = doc.TireShoulders.Shape.copy()
        ground.Placement = doc.Rolling.Placement*ground.Placement
        floor = ground.optimalBoundingBox(False).ZMin
        lowest = 1e3
        for name in ("Frame", "Carrier", "Rolling", "ServoDrive", "Rotor", "Chassis"):
            group = getattr(doc, name)
            for obj in group.Group:
                if not obj.Visibility or not hasattr(obj, "Shape") or obj.Label == "Radial tire":
                    continue
                body = obj.Shape.copy()
                body.Placement = group.Placement*body.Placement
                lowest = min(lowest, body.optimalBoundingBox(False).ZMin-floor)
        print("Travel", swing, angle, "heading/camber", heading, camber,
              "wheel", doc.Rolling.Placement.Base, "ground gap", lowest)
        assert lowest > 0
    d.set("B5", "8 deg")
    d.set("B2", "-55 deg")
    doc.recompute()
    assert abs(d.Swing.Value-4) < 1e-6 and abs(d.SteeringAngle.Value+47) < 1e-6
    for key in ("B5", "B2"):
        d.set(key, "0 deg")
    doc.recompute()


def check_assembly(doc, groups, volumes):
    d = doc.Dimensions
    objects = {o.Label: (o, h) for name in groups for h in [getattr(doc, name)]
               for o in h.Group if o.Visibility and hasattr(o, "Shape")}
    assert len(objects) == 68
    assert set(volumes) <= set(objects)
    for name, volume in volumes.items():
        assert abs(objects[name][0].Shape.Volume-volume) < .001, name

    def local(label):
        obj, group = objects[label]
        shape = obj.Shape.copy()
        shape.Placement = doc.Frame.Placement.inverse()*group.Placement*shape.Placement
        return shape

    def disjoint(a, b, x, y):
        if x.BoundBox.intersect(y.BoundBox):
            overlap = x.common(y).Volume
            assert abs(overlap) < 1e-6, (a, b, overlap)

    shapes = {key: local(key) for key in objects}
    for a, b in itertools.combinations(objects, 2):
        disjoint(a, b, shapes[a], shapes[b])
    print(len(objects), "parts,", math.comb(len(objects), 2), "neutral pairs passed")
    left, right = "Steering_Carrier_Left", "Steering_Carrier_Right"
    pin, fork = "M3 kingpin", "Kingpin_Support"
    tire = "Radial tire"
    assert np.allclose([d.ArmHeight.Value, d.TrayHeight.Value, d.AxleHeight.Value, d.Spacing.Value,
                        d.DriveSpacing.Value, d.MotorY.Value-d.RotorFaceY.Value], [80, 18, 24, 53, 30, 25])
    assert np.allclose([d.KingY.Value, d.SupportSpan.Value, doc.Pin.Height.Value], [29, 71.7, 95])
    arch = shapes["Fender"]
    assert arch.distToShape(shapes[left])[0] >= d.FenderFit.Value-1e-5
    assert abs(shapes["Fender_Mount"].optimalBoundingBox(False).ZLength-1.2) < 1e-5
    for surface in (left, "Fender"):
        assert shapes["Fender_Mount"].distToShape(shapes[surface])[0] < 1e-5
    assert abs(arch.distToShape(shapes[tire])[0]-5) < 1e-5
    assert arch.distToShape(shapes["Drive_Pinion"])[0] >= 1-1e-6
    # The flat seat is directly above the tread. Check the full rotation envelope.
    envelope = Part.makeCylinder(33, 27, V(15, -42.5, 24), V(0, 1, 0))
    assert abs(arch.distToShape(envelope)[0]-5) < 1e-5
    # Check the complete M2 diameter through the carrier and shim, and
    # the 3 mm thread engagement below the shim in the nominal assembly.
    for name in ("M2x6 fender bolt", "M2x6 fender bolt001"):
        bolt = shapes[name]
        box = bolt.optimalBoundingBox(False)
        seat = d.DeckZ.Value-2
        face = shapes["Fender_Mount"].optimalBoundingBox(False).ZMin
        assert np.allclose([box.ZMax, seat-box.ZMin, face-box.ZMin], [seat+1.5, 6, 3])
        assert abs(bolt.distToShape(shapes[left])[0]) < 1e-6
        assert abs(bolt.distToShape(shapes["Fender_Mount"])[0]-.15) < 1e-6
        assert abs(bolt.distToShape(arch)[0]) < 1e-6
        # Include the M2 thread crests at the tip when checking tyre clearance.
        tip = V(box.Center.x, box.Center.y, box.ZMin)
        gap = Part.makeCylinder(1, 6, tip).distToShape(envelope)[0]
        assert gap > 8.59, (name, gap)
        print(name, "full diameter to tyre envelope", gap)
    for label, gap in ((left, 2.5), (right, 8.5), (fork, 8.83362893), (pin, 12.84652803),
                       ("Drive_Pinion", 1.5), ("2208 rotor", 10.5), ("2208 stator", 29),
                       ("Steering_Gear", 12.7), ("Steering_Pinion", 12.7161855)):
        distance = shapes[label].distToShape(shapes[tire])[0]
        assert abs(distance-gap) < 1e-5, (label, distance)
    assert abs(shapes["Wheel trim"].distToShape(shapes[tire])[0]-1.35) < 1e-5
    assert shapes["Servo lead"].distToShape(shapes["Steering_Pinion"])[0] > 2
    for label in ("Drive_Pinion", "2208 rotor", "2208 stator", "Wheel"):
        print("kingpin distance", label, shapes[pin].distToShape(shapes[label])[0])

    # Measure the loaded document in world coordinates, independently of the sheet.
    ends = sorted([doc.Frame.Placement.multVec(f.CenterOfMass)
                   for f in doc.Pin.Shape.Faces if isinstance(f.Surface, Part.Plane)], key=lambda p: p.z)
    delta = ends[1]-ends[0]
    caster = math.degrees(math.atan2(-delta.x, delta.z))
    assert delta.x < 0 and abs(caster-15) < 1e-6 and abs(delta.y) < 1e-6
    print("Kingpin rearward tilt", caster, "dx, dz", delta.x, delta.z)
    for seat in ("LowerOuter", "UpperOuter"):
        center = doc.Carrier.Placement.multVec(doc.getObject(seat).Shape.Solids[0].CenterOfMass)
        assert (center-ends[0]).cross(delta).Length < 1e-5
    # Measure the long parallel edges of the actual upper arm in plan.
    edges = [edge for edge in shapes["Swing_Arm_Upper"].Edges if edge.Length > 150 and
             abs(edge.BoundBox.ZMin-95) < 1e-6 and isinstance(edge.Curve, Part.Line)]
    assert len(edges) == 2
    along = edges[0].tangentAt(0)
    width = (edges[1].CenterOfMass-edges[0].CenterOfMass).cross(along).Length
    top = doc.Frame.Placement.Rotation.multVec(along)
    plan_angle = math.degrees(math.atan2(abs(top.y), abs(top.x)))
    assert top.x*top.y > 0 and np.allclose([width, plan_angle], [35, 30], atol=1e-6)
    pivot = doc.SuspensionJoint.Placement1.Base
    assert np.allclose([pivot.z, abs(pivot.dot(along))], [89, 179])
    assert pivot.x < 0 and pivot.y < 0
    print("Upper arm width and plan angle", width, plan_angle)
    assert np.allclose([doc.AxleShaft.Radius.Value, doc.AxleShaft.Height.Value,
                        d.WheelBore.Value, d.WheelBearingSeat.Value], [1.5, 70, 3.1, 8.1])
    for side, y in (("Left", -47), ("Right", -4)):
        for label in (side+" outer race", side+"InnerRace"):
            assert (shapes[label].Solids[0].CenterOfMass-V(15, y, 24)).Length < 1e-5
    assert shapes["M3 wheel axle"].distToShape(shapes["Drive_Pinion"])[0] > 16
    for label, gap in (("2208 stator", 15.7420615), ("2208 rotor", 13.25), (pin, 10.9121916),
                       ("Motor_Cover", 9.95)):
        assert abs(shapes["M3 wheel axle"].distToShape(shapes[label])[0]-gap) < 1e-5, label
    for label, gap in (("2208 rotor", 1.2), ("2208 stator", 1.3), ("Drive_Pinion", .6), ("Wheel", 1.7)):
        actual = shapes["Motor_Cover"].distToShape(shapes[label])[0]
        assert abs(actual-gap) < 1e-5, (label, actual)
    print("Bearing centres, axle and cover gaps passed")

    def solve(angle, roll):
        d.set("B2", f"={angle} deg")
        d.set("B3", f"={roll} deg")
        doc.recompute()
        assert doc.Assembly.solve() == 0
        doc.recompute()
        assert all(o.isValid() for o in doc.Objects)
        carrier = doc.Frame.Placement.inverse()*doc.Carrier.Placement
        assert doc.Frame.Placement.Rotation.isSame(App.Rotation(V(0, 1, 0), -d.Caster.Value), 1e-6)
        assert carrier.Rotation.isSame(App.Rotation(V(0, 0, 1), angle), 1e-6)
        relative = doc.Carrier.Placement.inverse()
        wheel = relative*doc.Rolling.Placement
        motor = relative*doc.Rotor.Placement
        output = relative*doc.ServoDrive.Placement
        assert (wheel.Base-V(15, -29, 24)).Length < 1e-5
        assert (motor.Base-V(39, -3.5, 42)).Length < 1e-5
        assert (output.Base-V(0, -53, 42.8)).Length < 1e-5
        assert wheel.Rotation.isSame(App.Rotation(V(0, 1, 0), roll-d.MotorAngle.Value), 1e-6)
        assert output.Rotation.isSame(App.Rotation(V(0, 0, 1), angle*68/38), 1e-6)
        phase = d.MotorAngle.Value+180+180/22+roll*38/22
        expected = App.Rotation(V(1, 0, 0), 90)*App.Rotation(V(0, 0, 1), phase)
        assert motor.Rotation.isSame(expected, 1e-6)

    for angle, roll in ((-47, -180), (-45, -90), (-25, 17), (0, 0), (25, 90), (45, 180), (47, 360)):
        solve(angle, roll)
        axis = doc.Rolling.Placement.Rotation.multVec(V(0, 1, 0))
        heading = math.degrees(math.atan2(-axis.x, axis.y))
        if abs(angle) == 47:
            assert abs(heading) > 45 and abs(angle*d.Ratio) < 90
            print("Road heading", heading, "servo input", angle*d.Ratio)
        for a, b in (("Wheel", "Drive_Pinion"), ("Steering_Gear", "Steering_Pinion")):
            distance = local(a).distToShape(local(b))[0]
            assert .06 < distance < .12, (a, b, distance)
        for moving in (left, right, "Fender", "Fender_Mount", "M2x6 fender bolt", "M2x6 fender bolt001",
                       "Carrier_Fairing", "Carrier_Inlay", "Wheel trim",
                       "Motor_Cover", "M3 wheel axle", "Steering_Gear_Cover", "Radial tire", "Wheel", "Drive_Pinion",
                       "2208 stator", "2208 rotor", "Servo lead", "M3 motor screw", "M3 motor screw001"):
            shape = local(moving)
            for member in (fork, "Swing_Arm_Upper", "Swing_Arm_Lower", "Upper link screw", "Lower link screw"):
                disjoint(member, moving, shapes[member], shape)
        for name in objects:
            if name.startswith("M2 cover screw"):
                assert shapes[fork].distToShape(local(name))[0] >= 1.5-1e-5
        disjoint("sector", left, shapes["Steering_Gear"], local(left))
        disjoint("sector", "cover", shapes["Steering_Gear"], local("Steering_Gear_Cover"))
        ground = doc.Rolling.Placement*doc.TireShoulders.Shape.Placement
        envelope = doc.TireShoulders.Shape.copy()
        envelope.Placement = ground
        plane = envelope.optimalBoundingBox(False).ZMin
        margins = []
        for label in objects.keys() - {tire}:
            part = local(label)
            part.Placement = doc.Frame.Placement*part.Placement
            margins.append(part.optimalBoundingBox(False).ZMin-plane)
        assert min(margins) > 3.5, margins
        print("Solved", angle, roll, "minimum nominal ground clearance", min(margins))
    check_suspension(doc)
    d.set("B4", "12 deg")
    solve(0, 0)
    assert d.Caster.Value == 12
    center = doc.SuspensionJoint.Placement1.Base
    tilted = doc.Frame.Placement.Rotation.multVec(V(-center.x, -center.y, 0))
    assert abs(math.degrees(math.atan2(tilted.y, tilted.x))-30) < 1e-6
    for pitch in (19, 23):
        d.set(d.getCellFromAlias("MountPitch"), f"{pitch} mm")
        doc.recompute()
        for screw in ("M3 motor screw", "M3 motor screw001"):
            for label in (right, "2208 stator"):
                disjoint(screw, label, local(screw), local(label))
    print("Caster and motor pitch edits passed")


def main(folder=HERE):
    folder = Path(folder).resolve()
    source = runpy.run_path(str(HERE/"generate_knuckle.py"))
    directory = source["part_directory"]
    mesh_sweep(folder, directory(folder, "wheel"))
    volumes = {}
    for title in ("Swing_Arm_Upper", "Swing_Arm_Lower", "Fender_Mount", "Wheel_Axle", "Swing_Assembly",
                  "Steering_Carrier_Right", "Steering_Carrier_Left", "Kingpin_Support", "Fender", "Servo_Seat",
                  "Motor_Cover", "Carrier_Fairing", "Carrier_Inlay", "Steering_Gear_Cover", "Steering_Gear", "Steering_Pinion", "SG90", "Drive_Pinion",
                  "Motor_2208_80T", "wheel", "wheel_trim", "Assembly"):
        path = source["part_path"](folder, title)
        if any(d.FileName and Path(d.FileName).resolve() == path for d in App.listDocuments().values()):
            raise RuntimeError(f"Close {title} before verification")
        doc = App.openDocument(str(path))
        try:
            parts = source["check_doc"](doc, title)
            if title == "Swing_Assembly":
                check_suspension(doc)
            elif title == "Assembly":
                check_assembly(doc, source["GROUPS"], volumes)
            else:
                volumes.update({o.Label: o.Shape.Volume for o in parts})
                if title not in ("SG90", "Motor_2208_80T", "Wheel_Axle"):
                    mesh = Mesh.Mesh(str(path.with_suffix(".stl")))
                    assert mesh.isSolid() and mesh.countComponents() == 1
                    assert not mesh.hasNonManifolds() and not mesh.hasSelfIntersections()
                    assert not mesh.hasNonUniformOrientedFacets()
                    assert abs(mesh.Volume/parts[0].Shape.Volume-1) < .001
                validate_part(doc, title, parts)
            print(title, "passed")
        finally:
            App.closeDocument(doc.Name)


if __name__ == "__main__":
    main()
