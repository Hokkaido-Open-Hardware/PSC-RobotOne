"""FOCモーター試験治具。単位 mm。FreeCAD 26.3 の Python コンソールで実行する。
import runpy
runpy.run_path('/absolute/path/generate_test_mount.py', run_name='__main__')

モーター軸を原点の +Z 方向とし、机の手前の縁を Y=28 に合わせる。
Z=0 が机との接触面および印刷面。左右の平坦部を万力で挟む。
"""
import FreeCAD as App

import math
from pathlib import Path
from tempfile import TemporaryDirectory

import Mesh
import MeshPart
import Part

V = App.Vector
OUTPUT = Path(__file__).resolve().with_name("TestMount.stl")
PITCH = 20.0
BORE = 3.4
PAD_WIDTH = 40.0
PAD_DEPTH = 40.0
PAD_HEIGHT = 3.0
MOUNT_HEIGHT = 6.0
HALF_NECK = 24.0
SHOULDER = 8.0
FRONT = -26.0
DESK = 28.0
BACK = DESK + PAD_DEPTH
PAD_START = HALF_NECK + SHOULDER
HALF_WIDTH = PAD_START + PAD_WIDTH
SLOT_WIDTH = 12.0
SLOT_LENGTH = 36.0
HOLES = [(x * PITCH / 2, y * PITCH / 2) for x in (-1, 1) for y in (-1, 1)]


def round_corners(shape, radius, *, abs_x=None, y=None):
    """左右対称の鉛直辺を選んで丸める。"""
    edges = [e for e in shape.Edges if e.BoundBox.ZLength > 0
             and (abs_x is None or abs(abs(e.CenterOfMass.x) - abs_x) < 1e-6)
             and (y is None or abs(e.CenterOfMass.y - y) < 1e-6)]
    return shape.makeFillet(radius, edges)


def shoulder_cut(side):
    """中央から万力の当て面まで、両端の接線が水平になるように板厚を落とす。"""
    def point(x, z):
        return V(side * x, FRONT - 1, z)

    middle = HALF_NECK + SHOULDER / 2
    curve = Part.BezierCurve()
    curve.setPoles([point(HALF_NECK, MOUNT_HEIGHT), point(middle, MOUNT_HEIGHT),
                    point(middle, PAD_HEIGHT), point(PAD_START, PAD_HEIGHT)])
    outside = HALF_WIDTH + 1
    top = MOUNT_HEIGHT + 1
    outline = Part.makePolygon([point(PAD_START, PAD_HEIGHT), point(outside, PAD_HEIGHT),
                                point(outside, top), point(HALF_NECK, top),
                                point(HALF_NECK, MOUNT_HEIGHT)])
    face = Part.Face(Part.Wire([curve.toShape()] + outline.Edges))
    return face.extrude(V(0, BACK - FRONT + 2, 0))


def build_mount():
    neck = Part.makeBox(2 * HALF_NECK, DESK - FRONT, MOUNT_HEIGHT, V(-HALF_NECK, FRONT, 0))
    crossbar = Part.makeBox(2 * HALF_WIDTH, PAD_DEPTH, MOUNT_HEIGHT, V(-HALF_WIDTH, DESK, 0))
    body = neck.fuse(crossbar).removeSplitter()
    body = round_corners(body, 12, y=FRONT)
    body = round_corners(body, 3, abs_x=HALF_WIDTH)
    body = round_corners(body, SHOULDER, abs_x=HALF_NECK, y=DESK)
    for side in (-1, 1):
        body = body.cut(shoulder_cut(side))

    # AS5600 基板の上下のコネクタ、配線、軸端を逃がす。
    slot = Part.makeBox(SLOT_WIDTH, SLOT_LENGTH, MOUNT_HEIGHT + 2,
                        V(-SLOT_WIDTH / 2, -SLOT_LENGTH / 2, -1))
    slot = round_corners(slot, 4)
    body = body.cut(slot)
    for x, y in HOLES:
        body = body.cut(Part.makeCylinder(BORE / 2, MOUNT_HEIGHT + 2, V(x, y, -1)))
    if len(body.Solids) != 1 or not body.isValid():
        raise ValueError("Invalid mount solid")
    return body


def check_stl(path, volume):
    """出力した STL を再読込し、形状と断面を照合する。"""
    mesh = Mesh.Mesh(str(path))
    if (not mesh.isSolid() or mesh.countComponents() != 1 or mesh.hasNonManifolds()
            or mesh.hasNonUniformOrientedFacets() or mesh.hasSelfIntersections()
            or mesh.hasCorruptedFacets()):
        raise ValueError("Invalid STL topology")
    if not math.isclose(mesh.Volume, volume, rel_tol=0.001):
        raise ValueError("STL volume mismatch")

    def check(actual, expected):
        if not math.isclose(actual, expected, abs_tol=0.01):
            raise ValueError(f"Measured {actual}, expected {expected} mm")

    box = mesh.BoundBox
    check(box.XLength, 2 * HALF_WIDTH)
    check(box.YLength, BACK - FRONT)
    check(box.ZMin, 0)
    check(box.ZMax, MOUNT_HEIGHT)
    for side in (-1, 1):
        pad = [p.Vector for p in mesh.Points if side * p.Vector.x >= PAD_START
               and p.Vector.z > 0]
        check(max(p.x for p in pad) - min(p.x for p in pad), PAD_WIDTH)
        check(max(p.y for p in pad) - min(p.y for p in pad), PAD_DEPTH)
        for p in pad:
            check(p.z, PAD_HEIGHT)

    for z in (0.1, MOUNT_HEIGHT / 2 + 0.1, MOUNT_HEIGHT - 0.1):
        loops = mesh.crossSections([((0, 0, z), (0, 0, 1))])[0]
        if len(loops) != 2 + len(HOLES):
            raise ValueError(f"Unexpected cross section at Z={z}")
        # 外周、配線用開口、ボルト穴の順に断面の幅が小さくなる。
        def width(ring):
            return max(p.x for p in ring) - min(p.x for p in ring)

        _, slot, *bores = sorted(loops, key=width, reverse=True)
        check(width(slot), SLOT_WIDTH)
        check(max(p.y for p in slot) - min(p.y for p in slot), SLOT_LENGTH)
        for x, y in HOLES:
            loop = min(bores, key=lambda ring: math.hypot(ring[0].x - x, ring[0].y - y))
            check(width(loop), BORE)
            for p in loop:
                check(math.hypot(p.x - x, p.y - y), BORE / 2)
    print(f"STL OK: {box.XLength} x {box.YLength} x {box.ZLength} mm, "
          f"{mesh.CountFacets} triangles, {mesh.Volume:.2f} mm^3")


def main():
    body = build_mount()
    mesh = MeshPart.meshFromShape(Shape=body, LinearDeflection=0.01,
                                  AngularDeflection=0.1, Relative=False)
    with TemporaryDirectory(dir=OUTPUT.parent) as tmp:
        path = Path(tmp) / OUTPUT.name
        mesh.write(str(path))
        check_stl(path, body.Volume)
        path.replace(OUTPUT)


if __name__ == "__main__":
    main()
