"""Check the delivered 80/20 pair. Run with FreeCAD's NumPy and Shapely 2."""
import FreeCAD as App
import Part
import Draft
import InvoluteGearFeature

from pathlib import Path
import math
import numpy as np
import shapely as sh

HERE = Path(__file__).resolve().parent


def contour(path, internal):
    # Use the exposed tooth ends, opposite the plate and motor flange.
    mesh = np.fromfile(path, dtype="3f4,(3,3)f4,u2", offset=84)["f1"].astype(float)
    top = 13 if internal else 15.5
    assert mesh[:, :, 2].min() == 0 and np.isclose(mesh[:, :, 2].max(), top)
    points = mesh.reshape(-1, 3)
    radii = np.linalg.norm(points[:, :2], axis=1)
    dims = [(1.75, 0, 10 if internal else 10.35)]
    if internal:
        dims.extend([(5, 3, 10), (45, 0, 13)])
    else:
        dims.extend([(4.7, 13.3, top), (12.5, 11, 13)])
    for radius, z0, z1 in dims:
        z = points[np.abs(radii - radius) < .0001, 2]
        assert np.allclose([z.min(), z.max()], [z0, z1])
    triangles = mesh[(mesh[:, :, 2] == (top if internal else 0)).all(axis=1), :, :2]
    face = sh.coverage_union_all(sh.polygons(triangles))
    assert face.geom_type == "Polygon" and face.is_valid
    assert len(face.interiors) == (1 if internal else 4)
    xy = np.array((face.interiors[0] if internal else face.exterior).coords)
    pitch, count, low, high = (40, 80, 39, 41.25) if internal else (10, 20, 8.75, 11)
    r = np.linalg.norm(xy, axis=1)
    assert np.allclose([r.min(), r.max()], [low, high], atol=.0001)
    assert np.count_nonzero(np.diff(r > pitch)) == 2 * count
    print(path.name, count, "teeth, radii", r.min(), r.max())
    return xy


def rotation(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, s], [-s, c]])


def check_mount(directory, head_diameter=3.8, head_height=1.4):
    """Compare the final BReps, with fastener and straight-driver envelopes."""

    V = App.Vector

    def read(path, name):
        # Do not close a document the user already has open.
        doc = next((d for d in App.listDocuments().values()
                    if d.FileName and Path(d.FileName).resolve() == path.resolve()), None)
        if doc:
            return doc.getObject(name).Shape.copy()
        doc = App.openDocument(str(path.resolve()))
        try:
            return doc.getObject(name).Shape.copy()
        finally:
            App.closeDocument(doc.Name)

    def opening_centers(shape, height, radius):
        pts = []
        for edge in shape.Edges:
            if edge.isClosed() and isinstance(edge.Curve, Part.Circle):
                c = edge.Curve
                p = c.Location
                if (abs(p.z - height) < 1e-5 and abs(c.Radius - radius) < 1e-5
                        and abs(math.hypot(p.x, p.y) - 6) < 1e-5):
                    pts.append((round(p.x, 6), round(p.y, 6)))
        return sorted(pts)

    ring = read(directory / "Internal_Gear.FCStd", "Internal_Gear")
    arm = read(HERE.parents[3] / "FOC_Motor_Testbench/Pendulum/Pendulum.FCStd", "Pendulum")
    motor = read(HERE.parent / "bldc_motor_2208_80T/bldc_motor_2208_80T.FCStd", "Rotor")
    arm.rotate(V(), V(1, 0, 0), 180)
    centers = opening_centers(motor, 24.25, 1)
    assert len(centers) == 3 and centers == opening_centers(arm, 0, 1.15)
    assert centers == opening_centers(ring, 0, 1.15) == opening_centers(ring, 1.6, 1.15)
    assert centers == opening_centers(ring, 1.6, 2.3)
    print("Coincident flange axes", centers)
    assert arm.optimalBoundingBox(False).XMin < -180
    assert abs(arm.optimalBoundingBox(False).ZMax) < 1e-6
    assert ring.common(arm).Volume < 1e-7
    # M3 shank and low head in the existing central blind relief.
    spindle = Part.makeCylinder(1.5, 20).fuse(Part.makeCylinder(3, 1.3, V(0, 0, -1.3)))
    assert 1.6 + head_height <= 3 and head_diameter < 4.6
    for x, y in centers:
        # 10 mm under the screw head. Washer/nut lie beyond the arm's far face.
        screw = Part.makeCylinder(1, 10, V(x, y, -8.4))
        head = Part.makeCylinder(head_diameter / 2, head_height, V(x, y, 1.6))
        tool = Part.makeCylinder(2.2, 12, V(x, y, 1.6 + head_height))
        fixing = Part.makeCompound([screw, head, tool])
        assert spindle.distToShape(fixing)[0] > 0
        assert ring.common(fixing).Volume < 1e-7
        assert arm.common(fixing).Volume < 1e-7
    for shape in (ring, arm):
        assert shape.common(spindle).Volume < 1e-7
    print("M3, M2 and driver envelopes clear, head top", 1.6 + head_height)
    assert 30 - 11 > 6 + 2.3 and 3.2 - (1.6 + head_height) >= .2 - 1e-6

    # Use the direct-drive pendulum interface for the 100T. The 80T CAD
    # separately checks the bolt pattern and rotor face, not the 100T boss.
    pin = read(directory / "Pinion_Gear.FCStd", "Pinion_Gear")
    top = 15.5
    seat = top - 3.4
    motor.rotate(V(), V(1, 0, 0), 180)
    motor.translate(V(0, 0, top + 24.25))
    assert centers == opening_centers(motor, top, 1)
    assert centers == opening_centers(pin, top, 1.15) == opening_centers(pin, seat, 1.15)
    assert centers == opening_centers(pin, 0, 2.3) == opening_centers(pin, seat, 2.3)
    assert centers == opening_centers(arm, -3.4, 1.15) == opening_centers(arm, -3.4, 2.3)
    for shape, z in ((arm, 0), (pin, top)):
        for h in (z, z - 2.2):
            assert any(e.isClosed() and isinstance(e.Curve, Part.Circle)
                       and (e.Curve.Location - V(0, 0, h)).Length < 1e-6
                       and abs(e.Curve.Radius - 4.7) < 1e-6 for e in shape.Edges)
    assert pin.common(motor).Volume < 1e-7 and pin.distToShape(motor)[0] < 1e-6
    boss = Part.makeCylinder(4.5, 1.8, V(0, 0, top), V(0, 0, -1))
    assert pin.distToShape(boss)[0] > .2 - 1e-6
    for x, y in centers:
        screw = Part.makeCylinder(1, 6, V(x, y, seat))
        head = Part.makeCylinder(head_diameter / 2, head_height, V(x, y, seat), V(0, 0, -1))
        driver = Part.makeCylinder(2.2, seat, V(x, y, seat - head_height), V(0, 0, -1))
        fixing = Part.makeCompound([screw, head, driver])
        assert pin.common(fixing).Volume < 1e-7 and boss.distToShape(fixing)[0] > 0
        assert motor.common(screw).Volume < 1e-7
        assert head.BoundBox.ZMin >= 0 and abs(screw.BoundBox.ZMax - top - 2.6) < 1e-6
    # The complete disk stays above the ring at every input angle.
    mounted = read(directory / "Internal_Gear_Assembly.FCStd", "Pinion_Gear")
    assert abs(mounted.Volume - pin.Volume) < 1e-6
    assert (mounted.Placement.Base - V(30, 0, 3.2)).Length < 1e-6
    flange_bottom = min(e.Curve.Location.z for e in mounted.Edges
                        if e.isClosed() and isinstance(e.Curve, Part.Circle)
                        and abs(e.Curve.Radius - 11.5) < 1e-6)
    gap = flange_bottom - ring.optimalBoundingBox(False).ZMax
    assert abs(gap - .2) < 1e-6
    print("Rotor interface and M2x6 clear, flange to ring gap", gap)


def main(directory=HERE):
    directory = Path(directory)
    check_mount(directory)
    ring = contour(directory / "Internal_Gear.stl", True)
    pin = contour(directory / "Pinion_Gear.stl", False)
    # In the ring frame the pinion center rotates by -a/4, its teeth by 3a/4.
    # Shrink the available space by 0.08 mm to bound clearance at every sample.
    cavity = sh.Polygon(ring)
    inset = cavity.buffer(-.08, quad_segs=32)
    sh.prepare(inset)
    step = .25
    n = round(1440 / step)
    for direction in (1, -1):
        for i in range(n + 1):
            a = math.radians(direction * i * step)
            center = np.array([30., 0.]) @ rotation(-a / 4)
            gear = sh.Polygon(pin @ rotation(.75 * a) + center)
            assert inset.contains_properly(gear), (direction, i)
        print(direction, n + 1, "poses clear")
    motion = (30 / 4 + .75 * 11) * math.radians(step / 2)
    print("Max motion to nearest sample", motion, "mm")
    assert 30 - 5 - 11 >= 14 and .08 > motion
    # Approach each working flank over one complete mesh period.
    sh.prepare(cavity)
    for offset in (-.53, .53):
        for a in np.radians(np.linspace(0, 18, 901)):
            center = np.array([30., 0.]) @ rotation(-a / 4)
            gear = sh.Polygon(pin @ rotation(.75 * a + math.radians(offset)) + center)
            assert cavity.contains_properly(gear), (offset, a)
        print("Near-contact phase", offset, "degrees clear")
    alpha = math.radians(20)
    c = math.cos(alpha)
    # Path of contact measured from the pinion base tangent point.
    start = math.sqrt(39**2 - (40*c)**2) - 30 * math.sin(alpha)
    stop = math.sqrt(11**2 - (10*c)**2)
    base_pitch = math.pi * c
    ratio = (stop - start) / base_pitch
    first = math.hypot(10*c, start)
    last = math.hypot(40*c, stop + 30*math.sin(alpha))
    print("Contact path", start, stop, "pitch", base_pitch, "ratio", ratio)
    print("Limiting contact radii", first, last)
    assert start > 0 and ratio > 1 and 20 > 2 / math.sin(alpha)**2


if __name__ == "__main__":
    main()
