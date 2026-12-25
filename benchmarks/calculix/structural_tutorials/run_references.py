"""구조 기본 예제의 CalculiX 기준 값을 만든다.

사용: python3 run_references.py [예제 이름 ...]   (이름이 없으면 모두)
      python3 run_references.py --shapes           (STEP 형상만 다시 만든다)

예제마다 요소 크기 두 가지로 풀어 가는 쪽의 값과 두 값의 차이 (`change`)를 references.toml에 적는다.
"""
import math
import pathlib
import sys
import tempfile

import gmsh
import numpy as np

from ccx_model import MM, CcxModel
from frame_model import solve_frame
from shell_model import ShellModel, stress_fields

HERE = pathlib.Path(__file__).resolve().parent
SHAPES = HERE.parents[2] / "examples" / "structural_tutorials" / "shapes"
STEEL = (210e9, 0.3)
CASES = {}
occ = gmsh.model.occ
X, Y, Z = 0, 1, 2


def case(function):
    CASES[function.__name__] = function
    return function


# ---------------------------------------------------------------- 형상 (mm)

def quarter_ring(inner, outer, height, angle=math.pi / 2):
    big, small = (occ.addCylinder(0, 0, 0, 0, 0, height, radius, angle=angle) for radius in (outer, inner))
    return occ.cut([(3, big)], [(3, small)])


def ring_with_stiffener():
    stiffener = occ.addBox(-5, -100, 0, 10, 200, 10)
    tube = occ.cut([(3, occ.addCylinder(0, 0, 0, 0, 0, 10, 102.5))], [(3, occ.addCylinder(0, 0, 0, 0, 0, 10, 97.5))])[0]
    body = occ.fuse([(3, stiffener)], tube)[0]
    occ.cut(body, [(3, occ.addCylinder(0, 0, 0, 0, 0, 20, 3))])


def shaft_shoulder():
    """축 (z) 둘레의 90도 조각. 반지름 37.5 → 25 mm, 턱의 필렛 5 mm."""
    points = [occ.addPoint(r, 0, z) for r, z in ((0, 0), (37.5, 0), (37.5, 50), (30, 50), (25, 55), (25, 100), (0, 100))]
    center = occ.addPoint(30, 0, 55)
    lines = [occ.addLine(points[k], points[k + 1]) for k in (0, 1, 2)] + [occ.addCircleArc(points[3], center, points[4])]
    lines += [occ.addLine(points[4], points[5]), occ.addLine(points[5], points[6]), occ.addLine(points[6], points[0])]
    face = occ.addPlaneSurface([occ.addCurveLoop(lines)])
    return occ.revolve([(2, face)], 0, 0, 0, 0, 0, 1, math.pi / 2)


def ellipse_bar():
    curve = occ.addEllipse(0, 0, 0, 100, 50)
    occ.extrude([(2, occ.addPlaneSurface([occ.addCurveLoop([curve])]))], 0, 0, 1000)


def torque_tube():
    occ.cut([(3, occ.addCylinder(0, 0, 0, 0, 0, 50, 5))], [(3, occ.addCylinder(0, 0, 0, 0, 0, 50, 4))])


def hinged_beam():
    holes = [(3, occ.addCylinder(x, 0, 10, 0, 10, 0, 6)) for x in (10, 190)]
    occ.cut([(3, occ.addBox(0, 0, 0, 200, 10, 20))], holes)


def cone_shell():
    occ.cut([(3, occ.addCone(0, 0, 0, 0, 0, 1005, 1100, 1235))], [(3, occ.addCone(0, 0, 0, 0, 0, 1005, 1050, 1185))])


def elliptic_plate(inner, outer, height):
    """x ≥ 0, y ≥ 0인 4분의 1 타원 고리. inner와 outer는 (x 반지름, y 반지름)."""
    points = [occ.addPoint(*place, 0) for place in ((inner[0], 0), (outer[0], 0), (0, outer[1]), (0, inner[1]))]
    origin = occ.addPoint(0, 0, 0)

    def arc(first, last, radii):
        major = occ.addPoint(radii[0], 0, 0) if radii[0] >= radii[1] else occ.addPoint(0, radii[1], 0)
        return occ.addEllipseArc(first, origin, major, last)

    lines = [occ.addLine(points[0], points[1]), arc(points[1], points[2], outer), occ.addLine(points[2], points[3]),
             arc(points[3], points[0], inner)]
    occ.extrude([(2, occ.addPlaneSurface([occ.addCurveLoop(lines)]))], 0, 0, height)
    occ.remove([(0, origin)])


def bent_rod():
    """반지름 20 mm로 굽힌 지름 15 mm의 U자 막대. 두 끝은 y = 30 mm에 있다."""
    disk = occ.addDisk(-20, 0, 0, 7.5, 7.5, zAxis=[0, 1, 0], xAxis=[1, 0, 0])
    left = occ.extrude([(2, disk)], 0, 30, 0)
    bend = occ.revolve([(2, disk)], 0, 0, 0, 0, 0, 1, math.pi)
    right = occ.extrude([bend[0]], 0, 30, 0)
    occ.fuse([left[1]], [bend[1], right[1]])


def tapered_membrane():
    points = [occ.addPoint(x, y, 0) for x, y in ((0, -2500), (10000, -500), (10000, 500), (0, 2500))]
    loop = occ.addCurveLoop([occ.addLine(points[k], points[(k + 1) % 4]) for k in range(4)])
    occ.extrude([(2, occ.addPlaneSurface([loop]))], 0, 0, 50)


def section_arch():
    """반고리. 바깥 원호는 (-105, 0), (-19, 65), (67, 0)을 지나고 안쪽 반지름은 47 mm, 두께는 z로 ±15 mm."""
    # 두 끝에서 같은 거리인 x = -19 위에 중심이 있다: 86² + h² = (65 + h)²
    drop = (86**2 - 65**2) / 130
    center, inner_center = occ.addPoint(-19, -drop, -15), occ.addPoint(0, 0, -15)
    outer = [occ.addPoint(x, y, -15) for x, y in ((-105, 0), (-19, 65), (67, 0))]
    inner = [occ.addPoint(x, y, -15) for x, y in ((47, 0), (0, 47), (-47, 0))]
    lines = [occ.addCircleArc(outer[k], center, outer[k + 1]) for k in (0, 1)] + [occ.addLine(outer[2], inner[0])]
    lines += [occ.addCircleArc(inner[k], inner_center, inner[k + 1]) for k in (0, 1)] + [occ.addLine(inner[2], outer[0])]
    return occ.extrude([(2, occ.addPlaneSurface([occ.addCurveLoop(lines)]))], 0, 0, 30)


def le11_solid():
    """축 (z) 둘레의 90도 조각: 반지름 1.0과 1.4 m의 공, 기울어진 바깥 면, 두께 0.2929 m의 원통."""
    corner, side = 1000 * math.sqrt(0.5), math.sqrt(0.75)
    places = ((1000, 0), (1400, 0), (1400 * side, 700), (1000, 1390), (1000, 1790), (corner, 1790), (corner, corner))
    points = [occ.addPoint(r, 0, z) for r, z in places]
    center = occ.addPoint(0, 0, 0)
    lines = [occ.addLine(points[0], points[1]), occ.addCircleArc(points[1], center, points[2])]
    lines += [occ.addLine(points[k], points[k + 1]) for k in (2, 3, 4, 5)] + [occ.addCircleArc(points[6], center, points[0])]
    face = occ.addPlaneSurface([occ.addCurveLoop(lines)])
    return occ.revolve([(2, face)], 0, 0, 0, 0, 0, 1, math.pi / 2)


def notched_angle():
    legs = occ.fuse([(3, occ.addBox(0, 0, 0, 10, 30, 10))], [(3, occ.addBox(0, 0, 0, 30, 10, 10))])[0]
    return occ.cut(legs, [(3, occ.addCylinder(10, 10, 0, 0, 0, 10, 6))])


STEP_SHAPES = {
    "pipe_quarter": lambda: quarter_ring(30, 50, 10),
    "disc_sector": lambda: quarter_ring(200, 400, 50, math.pi / 4),
    "ring_with_stiffener": ring_with_stiffener,
    "shaft_shoulder": shaft_shoulder,
    "ellipse_bar": ellipse_bar,
    "torque_tube": torque_tube,
    "hinged_beam": hinged_beam,
    "cone_shell": cone_shell,
    "nafems_le1": lambda: elliptic_plate((2000, 1000), (3250, 2750), 100),
    "nafems_le10": lambda: elliptic_plate((2000, 1000), (3250, 2750), 600),
    "nafems_fv32": tapered_membrane,
    "bent_rod": bent_rod,
    "section_arch": section_arch,
    "nafems_le11": le11_solid,
}


def write_shapes():
    SHAPES.mkdir(parents=True, exist_ok=True)
    for name, build in STEP_SHAPES.items():
        gmsh.clear()
        build()
        occ.synchronize()
        gmsh.write(str(SHAPES / f"{name}.step"))


# ---------------------------------------------------------------- 격자와 자리 고르기

def bar(size_mm, divisions, origin=(0, 0, 0)):
    """축에 나란한 상자를 20절점 육면체로 나눈다."""
    tag = occ.addBox(*origin, *size_mm)
    occ.synchronize()
    for _, curve in gmsh.model.getEntities(1):
        lo_hi = np.array(gmsh.model.getBoundingBox(1, curve)).reshape(2, 3)
        axis = int(np.argmax(lo_hi[1] - lo_hi[0]))
        gmsh.model.mesh.setTransfiniteCurve(curve, divisions[axis] + 1)
    for _, surface in gmsh.model.getEntities(2):
        gmsh.model.mesh.setTransfiniteSurface(surface)
        gmsh.model.mesh.setRecombine(2, surface)
    gmsh.model.mesh.setTransfiniteVolume(tag)


def extruded_quads(size_mm, bottom, height, layers):
    """z = 0의 면들을 사각형으로 나눈 뒤 밀어 올려 육면체와 쐐기를 만든다."""
    occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", size_mm)
    return occ.extrude(bottom, 0, 0, height, [layers], recombine=True)


def tetrahedra(size_mm, small_mm=None, near=None):
    """사면체 격자. near(x, y, z) [mm]가 0이면 small_mm, 1이면 size_mm인 크기를 쓴다."""
    occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)
    gmsh.model.mesh.setSizeCallback(
        lambda dim, tag, x, y, z, lc: size_mm if near is None else small_mm + (size_mm - small_mm) * min(1.0, max(0.0, near(x, y, z))))


def surfaces_where(test):
    """경계 상자 (mm, 2×3)가 test를 만족하는 면의 번호."""
    return [tag for _, tag in gmsh.model.getEntities(2) if test(np.array(gmsh.model.getBoundingBox(2, tag)).reshape(2, 3))]


def flat(axis, value):
    return surfaces_where(lambda box: np.all(np.abs(box[:, axis] - value) < 1e-3))


def on(axis, value_mm):
    return lambda x: np.abs(x[:, axis] - value_mm * MM) < 1e-7


def both(*tests):
    return lambda x: np.logical_and.reduce([test(x) for test in tests])


def pull(value):
    return lambda x, n: value * n


def points(model, fields, **places):
    """이름=(자리 mm, 성분들) -> 기록"""
    return {"points": {name: {"position": [round(c * MM, 9) for c in place]} | {key: model.at(fields, np.array(place) * MM)[key] for key in keys}
                       for name, (place, keys) in places.items()}}


# ---------------------------------------------------------------- FreeCAD FEM 예제

@case
def box_static(work, scale):
    count = round(20 / scale)
    bar((10, 10, 10), (count,) * 3)
    model = CcxModel(200e9, 0.3)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.add_force(flat(Z, 10), (0, 0, -40000.0))
    model.add_traction(flat(X, 10), pull(-1e9))
    return points(model, model.solve_static(work), corner=((10, 10, 10), ("ux", "uy", "uz")), middle=((5, 5, 5), ("mises", "xx", "zz")))


@case
def box_frequency(work, scale):
    bar((10, 10, 10), (round(12 / scale),) * 3)
    return {"frequencies": CcxModel(200e9, 0.3, 7900.0).solve_frequency(work, 16)[6:]}


def cantilever(scale, load):
    count = round(6 / scale)
    bar((8000, 1000, 1000), (8 * count, count, count))
    model = CcxModel(*STEEL)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    load(model)
    return model


CANTILEVER_POINTS = {"end": ((8000, 500, 500), ("ux", "uz")), "top": ((4000, 500, 1000), ("xx", "mises"))}


@case
def cantilever_face_load(work, scale):
    model = cantilever(scale, lambda model: model.add_force(flat(X, 8000), (0, 0, -9e6)))
    return points(model, model.solve_static(work), **CANTILEVER_POINTS)


@case
def cantilever_node_load(work, scale):
    def load(model):
        corners = model.pick(both(on(X, 8000), lambda x: np.abs(x[:, Y] - 0.5) > 0.499999, lambda x: np.abs(x[:, Z] - 0.5) > 0.499999))
        model.force[corners, 2] = -9e6 / len(corners)

    model = cantilever(scale, load)
    return points(model, model.solve_static(work), middle=((6000, 500, 500), ("uz",)), top=((4000, 500, 1000), ("xx", "mises")))


@case
def cantilever_prescribed(work, scale):
    model = cantilever(scale, lambda model: model.fix(model.pick(on(X, 8000)), (3,), -0.25))
    return points(model, model.solve_static(work), middle=((4000, 500, 500), ("uz",)), top=((4000, 500, 1000), ("xx", "mises")))


def section_cantilever(work, scale, build, layers, place):
    """z = 0 단면을 만들고 x 방향으로 놓인 8 m 보로 본다: (단면 y, 단면 z, 길이) = (x, y, z)."""
    extruded_quads(100 * scale, build(), 8000, round(layers / scale))
    occ.synchronize()
    model = CcxModel(*STEEL)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    model.add_force(flat(Z, 8000), (0, -9e6, 0))
    fields = model.solve_static(work)
    end, top = model.at(fields, np.array((*place, 8000)) * MM), model.at(fields, np.array((0, 500 if place[1] == 0 else place[1], 4000)) * MM)
    # 케이스의 좌표 (길이가 x, 하중이 −z)로 바꾼다.
    return {"points": {"end": {"position": [8.0, place[0] * MM, place[1] * MM], "uz": end["uy"]},
                       "top": {"position": [4.0, 0.0, 0.5 if place[1] == 0 else place[1] * MM], "xx": top["zz"], "mises": top["mises"]}}}


@case
def cantilever_circle(work, scale):
    return section_cantilever(work, scale, lambda: [(2, occ.addDisk(0, 0, 0, 500, 500))], 60, (0, 0))


@case
def cantilever_pipe(work, scale):
    build = lambda: occ.cut([(2, occ.addDisk(0, 0, 0, 500, 500))], [(2, occ.addDisk(0, 0, 0, 400, 400))])[0]
    return section_cantilever(work, scale * 0.6, build, 60, (450, 0))


@case
def cantilever_rectangle(work, scale):
    bar((8000, 400, 1250), (round(48 / scale), round(4 / scale), round(12 / scale)))
    model = CcxModel(*STEEL)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.add_force(flat(X, 8000), (0, 0, -9e6))
    return points(model, model.solve_static(work), end=((8000, 200, 625), ("uz",)), top=((4000, 200, 1250), ("xx", "mises")))


@case
def selfweight_cantilever(work, scale):
    count = round(4 / scale)
    bar((32000, 1000, 1000), (32 * count, count, count))
    model = CcxModel(*STEEL, 7900.0)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.add_gravity(9.81, (0, 0, -1))
    return points(model, model.solve_static(work), end=((32000, 500, 500), ("uz",)), top=((16000, 500, 1000), ("xx",)))


def flexural_beam(scale, density=0.0, force=21.0):
    count = round(6 / scale)
    bar((1, 1.5, 8), (count, round(1.5 * count), 8 * count))
    model = CcxModel(*STEEL, density)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    model.add_force(flat(Z, 8), (0, 0, -force))
    return model


@case
def flexural_buckling(work, scale):
    return {"load_factors": flexural_beam(scale).solve_buckling(work)}


@case
def plate_buckling(work, scale):
    bar((8000, 6000, 50), (round(48 / scale), round(36 / scale), 2))
    model = CcxModel(*STEEL)
    middle = on(Z, 25)
    for axis, value in ((X, 0), (X, 8000), (Y, 0), (Y, 6000)):
        model.fix(model.pick(both(on(axis, value), middle)), (3,))
    model.fix(model.pick(both(on(X, 0), middle)), (1,))
    model.fix(model.pick(both(on(X, 0), on(Y, 0), middle)), (2,))
    model.add_force(flat(X, 8000), (-17162160.0, 0, 0))
    return {"load_factors": model.solve_buckling(work)}


@case
def lateral_torsional_buckling(work, scale):
    """I 단면 보의 양 끝에 굽힘 모멘트. 단면은 (y, z), 길이는 x."""
    flange, web, depth, width, length = 10.7, 7.1, 278.6, 150.0, 10000.0
    low, high = flange / 2, depth - flange / 2
    ys = (0.0, 75 - web / 2, 75.0, 75 + web / 2, width)
    rectangles = [(ys[k], ys[k + 1], z0, z1) for k in range(4) for z0, z1 in ((-low, 0), (0, low), (high, depth), (depth, depth + low))]
    rectangles += [(ys[k], ys[k + 1], low, high) for k in (1, 2)]
    # x = 0 단면을 만들어 x로 민다.
    faces = []
    for y0, y1, z0, z1 in rectangles:
        corners = [occ.addPoint(0, y, z) for y, z in ((y0, z0), (y1, z0), (y1, z1), (y0, z1))]
        faces.append((2, occ.addPlaneSurface([occ.addCurveLoop([occ.addLine(corners[k], corners[(k + 1) % 4]) for k in range(4)])])))
    faces, _ = occ.fragment(faces, [])
    occ.synchronize()
    for _, curve in gmsh.model.getEntities(1):
        box = np.array(gmsh.model.getBoundingBox(1, curve)).reshape(2, 3)
        span = (box[1] - box[0]).max()
        gmsh.model.mesh.setTransfiniteCurve(curve, (round(8 / scale) if span > 200 else round(3 / scale) if span > 20 else 1) + 1)
    for _, face in faces:
        gmsh.model.mesh.setTransfiniteSurface(face)
        gmsh.model.mesh.setRecombine(2, face)
    occ.extrude(faces, length, 0, 0, [round(100 / scale)], recombine=True)
    occ.synchronize()
    model = CcxModel(*STEEL)
    for x in (0, length):
        model.fix(model.pick(both(on(X, x), on(Y, 75), lambda p: (p[:, Z] > low * MM - 1e-7) & (p[:, Z] < high * MM + 1e-7))), (2, 3))
        for z, sign in ((0, 1), (depth, -1)):
            ends = surfaces_where(lambda box: np.all(np.abs(box[:, X] - x) < 1e-3) and box[0, Z] > z - low - 1e-3 and box[1, Z] < z + low + 1e-3)
            model.add_force(ends, ((1 if x == 0 else -1) * sign * 155350.0, 0, 0))
    model.fix(model.pick(both(on(X, 0), on(Y, 75), on(Z, high))), (1,))
    return {"load_factors": model.solve_buckling(work, 2)}


@case
def beam_frequency(work, scale):
    bar((3000, 100, 50), (round(60 / scale), round(4 / scale), round(4 / scale)))
    model = CcxModel(200e9, 0.3, 7900.0)
    model.fix(model.pick(both(on(X, 0), on(Z, 0))), (1, 2, 3))
    model.fix(model.pick(both(on(X, 3000), on(Z, 0))), (2, 3))
    return {"frequencies": model.solve_frequency(work, 10)}


@case
def clamped_beam_frequency(work, scale):
    bar((1000, 200, 100), (round(40 / scale), round(8 / scale), round(6 / scale)))
    model = CcxModel(100e9, 0.3, 2330.0)
    model.fix(model.pick(lambda x: on(X, 0)(x) | on(X, 1000)(x)), (1, 2, 3))
    return {"frequencies": model.solve_frequency(work, 5)}


@case
def rotating_disc(work, scale):
    quarter_ring(200, 400, 50, math.pi / 4)
    tetrahedra(14 * scale)
    model = CcxModel(*STEEL, 8000.0)
    model.fix(model.pick(on(Y, 0)), (2,))
    diagonal = model.pick(lambda x: np.abs(x[:, X] - x[:, Y]) < 1e-7)
    model.fix_cylindrical(diagonal, (0, 0, 0), (0, 0, 1), (2,))
    model.fix(model.pick(on(Z, 0)), (3,))
    model.add_centrifugal(2 * math.pi * 50, (0, 0, 0), (0, 0, 1))
    c = math.cos(math.pi / 8)
    s = math.sin(math.pi / 8)
    fields = model.solve_static(work)
    return points(model, fields, inside=((200, 0, 25), ("yy", "ux")), outside=((400, 0, 25), ("yy", "ux")), middle=((300 * c, 300 * s, 25), ("mises",)))


@case
def rotating_ring(work, scale):
    ring_with_stiffener()
    tetrahedra(2.8 * scale, 0.9 * scale, lambda x, y, z: (math.hypot(x, y) - 4) / 15)
    model = CcxModel(*STEEL, 8000.0)
    model.fix(model.pick(lambda x: np.hypot(x[:, 0], x[:, 1]) < 3.001 * MM), (1, 2, 3))
    model.add_centrifugal(2 * math.pi * 100, (0, 0, 0), (0, 0, 1))
    fields = model.solve_static(work)
    return points(model, fields, side=((102.5, 0, 5), ("ux",)), top=((0, 102.5, 5), ("uy",)), stiffener=((0, 50, 5), ("yy", "mises")),
                  inside=((97.5, 0, 5), ("yy",)))


@case
def pipe_pressure(work, scale):
    quarter_ring(30, 50, 10)
    tetrahedra(3 * scale)
    model = CcxModel(210e9, 0.0)
    for axis in (X, Y):
        model.fix(model.pick(on(axis, 0)), (axis + 1,))
    for value in (0, 10):
        model.fix(model.pick(on(Z, value)), (3,))
    bore = surfaces_where(lambda box: abs(box[1, X] - 30) < 1e-3 and abs(box[1, Y] - 30) < 1e-3)
    model.add_traction(bore, pull(-1e6))
    d = math.sqrt(0.5)
    return points(model, model.solve_static(work), inside=((30, 0, 5), ("ux", "yy", "xx", "mises")), outside=((50, 0, 5), ("ux", "yy")), middle=((40 * d, 40 * d, 5), ("mises",)))


@case
def plate_with_hole(work, scale):
    occ.cut([(3, occ.addBox(0, 0, 0, 150, 75, 10))], [(3, occ.addCylinder(0, 0, 0, 0, 0, 10, 25))])
    tetrahedra(8 * scale, 2.5 * scale, lambda x, y, z: (math.hypot(x, y) - 25) / 60)
    model = CcxModel(210e9, 0.0)
    for axis in (X, Y):
        model.fix(model.pick(on(axis, 0)), (axis + 1,))
    model.fix(model.pick(on(Z, 0)), (3,))
    model.add_force(flat(X, 150), (500.0, 0, 0))
    return points(model, model.solve_static(work), hole=((0, 25, 5), ("xx",)), end=((150, 0, 5), ("ux",)))


@case
def shaft_with_shoulder(work, scale):
    shaft_shoulder()
    tetrahedra(4.5 * scale, 0.8 * scale, lambda x, y, z: (math.hypot(math.hypot(x, y) - 26.5, z - 51.5) - 2) / 20)
    model = CcxModel(210e9, 0.0)
    for axis in (X, Y):
        model.fix(model.pick(on(axis, 0)), (axis + 1,))
    model.fix(model.pick(on(Z, 0)), (3,))
    model.add_traction(flat(Z, 100), pull(0.509e6))
    # 필렛의 원호에서 아래로 60도인 점과 끝
    r, z = 30 - 5 * math.cos(math.radians(15)), 55 - 5 * math.sin(math.radians(15))
    d = math.sqrt(0.5)
    return points(model, model.solve_static(work), fillet=((r * d, r * d, z), ("mises", "zz")), end=((0, 0, 100), ("uz",)))


@case
def ellipse_torsion(work, scale):
    bottom = [(2, occ.addPlaneSurface([occ.addCurveLoop([occ.addEllipse(0, 0, 0, 100, 50)])]))]
    extruded_quads(14 * scale, bottom, 1000, round(40 / scale))
    occ.synchronize()
    model = CcxModel(*STEEL)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    model.add_torque(flat(Z, 1000), (0, 0, 1000.0), (0, 0, 1.0))
    return points(model, model.solve_static(work), side=((0, 50, 500), ("zx",)), tip=((100, 0, 900), ("uy",)))


@case
def tube_torque(work, scale):
    torque_tube()
    tetrahedra(0.7 * scale)
    model = CcxModel(*STEEL)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    side = surfaces_where(lambda box: abs(box[1, X] - 5) < 1e-3 and box[1, Z] - box[0, Z] > 49)
    model.add_torque(side, (0, 0, 2500 * 5e-3), (0, 0, 0))
    return points(model, model.solve_static(work), end=((5, 0, 50), ("uy",)), middle=((4.5, 0, 25), ("yz", "mises")))


@case
def hinged_beam_pressure(work, scale):
    hinged_beam()
    tetrahedra(2.4 * scale)
    model = CcxModel(*STEEL)
    for x in (10, 190):
        hole = model.pick(lambda p: np.abs(np.hypot(p[:, 0] - x * MM, p[:, 2] - 10 * MM) - 6 * MM) < 1e-6)
        model.fix_cylindrical(hole, (x * MM, 0, 10 * MM), (x * MM, 1, 10 * MM), (1,))
    model.fix(model.pick(both(on(X, 0), on(Y, 0), on(Z, 0))), (2,))
    model.fix(model.pick(both(on(X, 200), on(Y, 0), on(Z, 0))), (2,))
    model.add_traction(flat(Z, 20), pull(-10e6))
    return points(model, model.solve_static(work), middle=((100, 5, 10), ("uz",)), bottom=((100, 5, 0), ("xx",)), end=((200, 5, 10), ("uz",)))


@case
def cone_edge_force(work, scale):
    cone_shell()
    tetrahedra(75 * scale)
    fixed = occ.addLine(occ.addPoint(0, -1235, 1005), occ.addPoint(0, -1185, 1005))
    loaded = occ.addLine(occ.addPoint(0, 1185, 1005), occ.addPoint(0, 1235, 1005))
    _, children = occ.fragment(gmsh.model.getEntities(3), [(1, fixed), (1, loaded)])
    occ.synchronize()
    fixed, loaded = [[tag for _, tag in group] for group in children[-2:]]
    model = CcxModel(*STEEL)
    model.fix(model.pick(both(on(Z, 1005), on(X, 0), lambda x: x[:, Y] < 0)), (1, 2, 3))
    model.add_line_force(loaded, (0, 10000.0, 0))
    return points(model, model.solve_static(work), top=((0, 1210, 1005), ("uy", "uz")), side=((1210, 0, 1005), ("ux", "uy")))


@case
def square_tube_twist(work, scale):
    outer, inner = 300.0, 270.0
    bottom = occ.cut([(2, occ.addRectangle(-150, -150, 0, outer, outer))], [(2, occ.addRectangle(-135, -135, 0, inner, inner))])[0]
    extruded_quads(15 * scale, bottom, 1000, round(40 / scale))
    occ.synchronize()
    model = CcxModel(200e9, 0.3)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    # 벽마다 벽을 따라 100 kN: 토크 4 × 100 kN × 0.1425 m
    force, area = 100e3, 0.285 * 0.015

    def shear(x, n):
        load = np.zeros_like(x)
        right, top = np.abs(x[:, 0]) > np.abs(x[:, 1]), np.abs(x[:, 1]) >= np.abs(x[:, 0])
        load[right, 1] = np.sign(x[right, 0]) * force / area
        load[top, 0] = -np.sign(x[top, 1]) * force / area
        return load

    model.add_traction(flat(Z, 1000), shear)
    return points(model, model.solve_static(work), end=((150, 0, 1000), ("uy",)), wall=((142.5, 0, 500), ("yz", "mises")))


@case
def two_material_rod(work, scale):
    low, high = occ.addBox(0, 0, 0, 10, 10, 10), occ.addBox(0, 0, 10, 10, 10, 10)
    occ.fragment([(3, low)], [(3, high)])
    tetrahedra(0.9 * scale)
    model = CcxModel(70e9, 0.35, materials={high: (200e9, 0.3, 0.0, 0.0)})
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    model.add_traction(flat(Z, 20), pull(-1e9))
    return points(model, model.solve_static(work), top=((5, 5, 20), ("uz",)), joint=((5, 5, 10), ("uz",)), lower=((5, 5, 5), ("zz", "mises")))


@case
def thermomech_bimetal(work, scale):
    low, high = occ.addBox(0, 0, 0, 100, 5, 1), occ.addBox(0, 0, 1, 100, 5, 1)
    occ.fragment([(3, low)], [(3, high)])
    tetrahedra(0.55 * scale)
    model = CcxModel(119e9, 0.343, expansion=16.5e-6, materials={high: (140e9, 0.29, 0.0, 1.25e-6)})
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.conductivities = {low: 398.0, high: 13.5}
    fields = model.solve_thermal_stress(work, [(model.pick(on(Z, 0)), 100.0), (model.pick(on(Z, 2)), 100.0), (model.pick(on(X, 0)), 0.0)])
    return points(model, fields, tip=((100, 2.5, 2), ("ux", "uz")), copper=((50, 2.5, 0), ("xx",)), invar=((50, 2.5, 2), ("xx",)))


@case
def plastic_plate_with_hole(work, scale):
    # 판의 폭과 두께의 절반. 한 끝을 고정하고 다른 끝을 130 MPa로 당긴다. 육면체 (C3D20R)로 푼다. 2차 사면체는 소성에서 뻣뻣하다.
    count = round(16 / scale)
    point = lambda x, y: occ.addPoint(x, y, 0)
    center = point(0, 0)
    ring = [point(50 * math.cos(angle), 50 * math.sin(angle)) for angle in np.linspace(0, math.pi, 5)]
    square = [point(*place) for place in ((100, 0), (100, 100), (0, 100), (-100, 100), (-100, 0))]
    ends = [point(*place) for place in ((200, 0), (200, 100), (-200, 100), (-200, 0))]
    arcs = [occ.addCircleArc(ring[k], center, ring[k + 1]) for k in range(4)]
    sides = [occ.addLine(square[k], square[k + 1]) for k in range(4)]
    spokes = [occ.addLine(ring[k], square[k]) for k in range(5)]
    right = [occ.addLine(*pair) for pair in ((square[0], ends[0]), (ends[0], ends[1]), (ends[1], square[1]))]
    left = [occ.addLine(*pair) for pair in ((square[3], ends[2]), (ends[2], ends[3]), (ends[3], square[4]))]
    loops = [[spokes[k], sides[k], spokes[k + 1], arcs[k]] for k in range(4)] + [right + [sides[0]], left + [sides[3]]]
    faces = [occ.addPlaneSurface([occ.addCurveLoop(loop)]) for loop in loops]
    occ.synchronize()
    for curve in arcs + sides + spokes + [right[1], left[1]]:
        gmsh.model.mesh.setTransfiniteCurve(curve, count + 1, "Progression", 1.05 if curve in spokes else 1.0)
    for curve in (right[0], right[2], left[0], left[2]):
        gmsh.model.mesh.setTransfiniteCurve(curve, count // 2 + 1)
    for face in faces:
        gmsh.model.mesh.setTransfiniteSurface(face)
        gmsh.model.mesh.setRecombine(2, face)
    occ.extrude([(2, face) for face in faces], 0, 0, 5, [1], recombine=True)
    occ.synchronize()
    model = CcxModel(210e9, 0.3)
    for axis, normal in ((Y, 2), (Z, 3)):
        model.fix(model.pick(on(axis, 0)), (normal,))
    model.fix(model.pick(on(X, -200)), (1, 2, 3))
    model.add_force(flat(X, 200), (130e6 * 0.1 * 0.005, 0, 0))
    # 하중 단계가 0.1이면 변위가 3%, 0.05이면 2% 크다.
    fields = model.solve_plastic(work, [(240e6, 0.0), (270e6, 0.025)], step=0.01)
    return points(model, fields, end=((200, 50, 0), ("ux",)), top=((0, 100, 0), ("uy",)), hole=((0, 50, 0), ("uy",)), ligament=((0, 75, 0), ("xx",)))


@case
def five_material_beam(work, scale):
    boxes = [occ.addBox(20 * k, 0, 0, 20, 10, 10) for k in range(5)]
    occ.fragment([(3, boxes[0])], [(3, tag) for tag in boxes[1:]])
    tetrahedra(1.5 * scale)
    steel, plastic, concrete = (200e9, 0.3, 0, 0), (3.64e9, 0.36, 0, 0), (32e9, 0.17, 0, 0)
    model = CcxModel(200e9, 0.3, materials=dict(zip(boxes, (steel, plastic, concrete, plastic, steel))))
    for value in (0, 100):
        model.fix(model.pick(on(X, value)), (1, 2, 3))
    model.add_force(flat(Z, 10), (0, 0, -10000.0))
    return points(model, model.solve_static(work), middle=((50, 5, 5), ("uz",)), plastic=((30, 5, 5), ("uz", "zx")), concrete=((50, 5, 0), ("xx",)))


@case
def bent_rod_squeeze(work, scale):
    bent_rod()
    tetrahedra(1.7 * scale)
    model = CcxModel(211e9, 0.29)
    ends = lambda sign: model.pick(both(on(Y, 30), lambda x: sign * x[:, 0] > 0))
    model.fix(ends(-1), (1,), 6e-3)
    model.fix(ends(1), (1,), -6e-3)
    model.fix(model.pick(on(Y, 30)), (2, 3))
    return points(model, model.solve_static(work), bottom=((0, -27.5, 0), ("uy", "xx", "mises")), inside=((0, -12.5, 0), ("uy", "xx")))


# ---------------------------------------------------------------- CalculiX 설명서

@case
def loaded_beam_frequency(work, scale):
    # 21개 절점에 48.155 N씩. 좌굴 하중에 아주 가까우므로 하중의 절반에서도 비교한다.
    return {"frequencies": flexural_beam(scale, 7800.0, 21 * 48.155 / 2).solve_frequency(work, 4, loaded=True)}


@case
def rotor(work, scale):
    # 원본은 끝면의 가운데 원 위 절점만 고정한다. 여기서는 끝면 전체를 고정한다.
    shaft = occ.addCylinder(0, 0, 0, 0, 0, 100.25, 1)
    disk = occ.addCylinder(0, 0, 50, 0, 0, 0.25, 5)
    body, _ = occ.fuse([(3, shaft)], [(3, disk)])
    occ.cut(body, [(3, occ.addCylinder(0, 0, -1, 0, 0, 102.25, 0.5))])
    tetrahedra(0.3 * scale)
    model = CcxModel(210e9, 0.3, 7800.0)
    model.fix(model.pick(on(Z, 0)), (1, 2, 3))
    model.fix(model.pick(on(Z, 100.25)), (1, 2, 3))
    return {"frequencies": model.solve_rotating_frequency(work, 9, 3.0853e8 ** 0.5)}


# ---------------------------------------------------------------- NAFEMS

def quarter_symmetry(model):
    for axis in (X, Y):
        model.fix(model.pick(on(axis, 0)), (axis + 1,))


def outer_side(model, radii):
    return [tag for tag in surfaces_where(lambda box: box[1, X] > radii[0] - 1 and box[1, Y] > radii[1] - 1 and box[1, Z] - box[0, Z] > 1)]


@case
def nafems_le1(work, scale):
    elliptic_plate((2000, 1000), (3250, 2750), 100)
    tetrahedra(160 * scale, 40 * scale, lambda x, y, z: (math.hypot(x - 2000, y) - 100) / 900)
    model = CcxModel(210e9, 0.3)
    quarter_symmetry(model)
    model.fix(model.pick(on(Z, 0)), (3,))
    model.add_traction(outer_side(model, (3250, 2750)), pull(10e6))
    return points(model, model.solve_static(work), D=((2000, 0, 50), ("yy",)))


@case
def nafems_le10(work, scale):
    elliptic_plate((2000, 1000), (3250, 2750), 600)
    # 바깥 면의 가운데 높이 선에 절점이 놓이도록 몸을 두 층으로 나눈다.
    occ.fragment(occ.getEntities(3), [(2, occ.addRectangle(0, 0, 300, 4000, 4000))])
    occ.synchronize()
    occ.remove([(2, tag) for _, tag in gmsh.model.getEntities(2) if len(gmsh.model.getAdjacencies(2, tag)[0]) == 0], recursive=True)
    tetrahedra(170 * scale, 55 * scale, lambda x, y, z: (math.dist((x, y, z), (2000, 0, 600)) - 100) / 900)
    model = CcxModel(210e9, 0.3)
    quarter_symmetry(model)
    model.fix(model.surface_nodes(outer_side(model, (3250, 2750))), (1, 2))
    model.fix([node for node in model.surface_nodes(outer_side(model, (3250, 2750))) if abs(model.position[node, 2] - 0.3) < 1e-6], (3,))
    model.add_traction(flat(Z, 600), pull(-1e6))
    return points(model, model.solve_static(work), D=((2000, 0, 600), ("yy",)))


@case
def nafems_le11(work, scale):
    """온도 T = r + z (°C, r과 z는 m)가 만드는 응력. 응력이 없던 온도는 0 °C다."""
    le11_solid()
    tetrahedra(45 * scale, 15 * scale, lambda x, y, z: (math.dist((x, y, z), (1000, 0, 0)) - 100) / 900)
    model = CcxModel(210e9, 0.3, expansion=2.3e-4)
    quarter_symmetry(model)
    for value in (0, 1790):
        model.fix(model.pick(on(Z, value)), (3,))
    model.temperature = lambda x: math.hypot(x[0], x[1]) + x[2]
    return points(model, model.solve_static(work), A=((1000, 0, 0), ("zz",)))


@case
def nafems_fv32(work, scale):
    tapered_membrane()
    tetrahedra(140 * scale)
    model = CcxModel(200e9, 0.3, 8000.0)
    model.fix(model.pick(on(X, 0)), (1, 2))
    model.fix(model.pick(on(Z, 0)), (3,))
    return {"frequencies": model.solve_frequency(work, 6)}


@case
def nafems_fv52(work, scale):
    bar((10000, 10000, 1000), (round(24 / scale), round(24 / scale), round(4 / scale)))
    model = CcxModel(200e9, 0.3, 8000.0)
    model.fix(model.pick(both(on(Z, 0), lambda x: (np.abs(x[:, 0] - 5) > 5 - 1e-6) | (np.abs(x[:, 1] - 5) > 5 - 1e-6))), (3,))
    return {"frequencies": [value for value in model.solve_frequency(work, 10) if value > 1.0]}


@case
def half_cylinder_and_box(work, scale):
    """상자는 반원기둥과 12 mm 떨어져 있고 하중이 닿게 하지 못한다 (FreeCAD의 .inp로 확인). 그래서 반원기둥만 푼다."""
    occ.cut([(3, occ.addCylinder(0, -42, 0, 500, 0, 0, 30))], [(3, occ.addBox(-10, -82, -40, 520, 40, 80))])
    tetrahedra(16 * scale, 2.2 * scale, lambda x, y, z: x / 150)
    model = CcxModel(200e9, 0.3)
    model.fix(model.pick(on(Y, -42)), (1, 2, 3))
    model.add_traction(flat(X, 0), pull(-100e6))
    return points(model, model.solve_static(work), top=((0, -12, 0), ("ux", "uy")), inside=((15, -22, 0), ("ux", "xx", "yy")))


@case
def section_print(work, scale):
    """반고리의 한 끝을 고정하고 다른 끝을 100 MPa로 밀 때, 비스듬한 단면에 걸리는 힘. 단면의 면을 격자에 넣는다."""
    arch = [entity for entity in section_arch() if entity[0] == 3]
    ends = [occ.addPoint(x, y, z) for x, y, z in ((-6.691961, -16.840161, -20), (75.156087, 79.421394, -20), (75.156087, 79.421394, 20), (-6.691961, -16.840161, 20))]
    plane = occ.addPlaneSurface([occ.addCurveLoop([occ.addLine(ends[k], ends[(k + 1) % 4]) for k in range(4)])])
    pieces = occ.fragment(arch, [(2, plane)])[0]
    occ.synchronize()
    occ.remove([entity for entity in pieces if entity[0] == 2 and len(gmsh.model.getAdjacencies(2, entity[1])[0]) == 0], recursive=True)
    tetrahedra(2.5 * scale)
    model = CcxModel(210e9, 0.3)
    foot = lambda x: x[:, X] < 0
    model.fix(model.pick(both(on(Y, 0), foot)), (1, 2, 3))
    model.add_traction(surfaces_where(lambda box: np.all(np.abs(box[:, Y]) < 1e-3) and box[0, X] > 0), pull(-100e6))
    # 고정한 쪽의 요소에서 재면 밖을 보는 법선이 미는 쪽을 향한다.
    held = min(gmsh.model.getEntities(3), key=lambda entity: occ.getCenterOfMass(*entity)[0])[1]
    cut = [tag for _, tag in gmsh.model.getEntities(2) if len(gmsh.model.getAdjacencies(2, tag)[0]) == 2]
    fields, section = model.solve_section(work, cut, held)
    record = points(model, fields, end=((57, 0, 0), ("ux", "uy")), top=((0, 55, 0), ("ux", "uy")))
    return record | {"sections": {"cut": section}}


@case
def notched_angle_bend(work, scale):
    notched_angle()
    tetrahedra(1.6 * scale, 0.6 * scale, lambda x, y, z: abs(math.hypot(x - 10, y - 10) - 6) / 6)
    model = CcxModel(200e9, 0.3)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.add_force(surfaces_where(lambda box: np.all(np.abs(box[:, X] - 10) < 1e-3) and box[0, Y] > 12), (4000.0, 0, 0))
    return points(model, model.solve_static(work), tip=((10, 30, 5), ("ux", "uy")), leg=((5, 23, 5), ("mises", "xx")), low=((6, 16, 5), ("mises", "xx")),
                  neck=((4, 10, 5), ("yy",)))


@case
def thin_plate_pull(work, scale):
    """10 × 10 × 0.3 mm 판의 한 변에 있는 여섯 자리를 100 N씩 당긴다. 힘은 두께에 고르게 나눈다."""
    occ.addBox(0, 0, 0, 10, 10, 0.3)
    for y in (2, 4, 6, 8):
        occ.fragment(occ.getEntities(3), [(1, occ.addLine(occ.addPoint(10, y, 0), occ.addPoint(10, y, 0.3)))])
    tetrahedra(0.3 * scale)
    model = CcxModel(210e9, 0.3)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    for y in (0, 2, 4, 6, 8, 10):
        line = [tag for _, tag in gmsh.model.getEntities(1) if np.allclose(gmsh.model.getBoundingBox(1, tag), (10, y, 0, 10, y, 0.3), atol=1e-3)]
        model.add_line_force(line, (100.0, 0, 0))
    return points(model, model.solve_static(work), middle=((5, 5, 0.15), ("ux", "xx", "yy")), near=((8, 5, 0.15), ("ux", "xx")), side=((5, 10, 0.15), ("uy", "xx")))


@case
def beam_over_cylinder(work, scale):
    """끝을 눌러 반원기둥 위로 감기는 외팔보 (y = 0에서 대칭인 반쪽). 다른 툴의 예제가 아니라 크게 움직이는 접촉의 확인용이다."""
    bar((200, 10, 4), (round(80 / scale), round(4 / scale), 2))
    occ.cut([(3, occ.addCylinder(100, 0, -25, 0, 10, 0, 20))], [(3, occ.addBox(50, 0, -50, 100, 10, 25))])
    tetrahedra(2.5 * scale)
    model = CcxModel(200e9, 0.3)
    model.fix(model.pick(on(X, 0)), (1, 2, 3))
    model.fix(model.surface_nodes(flat(Z, -25)), (1, 2, 3))
    model.fix(model.pick(on(Y, 0)), (2,))
    model.add_force(flat(X, 200), (0, 0, -1000.0))
    curved = surfaces_where(lambda box: box[0, Z] < -20 and box[1, Z] > -6 and box[1, Y] - box[0, Y] > 5)
    fields = model.solve_moving_contact(work, flat(Z, 0), curved, 1e15)
    return points(model, fields, tip=((200, 5, 2), ("ux", "uz")), over=((100, 5, 2), ("ux", "uz")), root=((20, 5, 4), ("xx",)))


def crane(work, pinned, divisions):
    """FreeCAD의 크레인: 점 20개, 지름 25 mm의 막대 54개. 점 7과 8 (1부터 셈)에 30 kN씩 준다."""
    places = [(2 * k + dx, y, z) for k in range(7) for dx, y, z in ((0, 2, 0), (0, 0, 0), (1, 1, 2)) if k < 6 or z == 0]
    lines = [(3 * k, 3 * k + 1) for k in range(7)]
    for k in range(6):
        corner = 3 * k
        lines += [(corner, corner + 3), (corner + 1, corner + 4), (corner + 1, corner + 3)]
        lines += [(corner + 2, other) for other in (corner, corner + 1, corner + 3, corner + 4)]
    lines += [(3 * k + 2, 3 * k + 5) for k in range(5)]
    load = (0, 0, -30e3)
    moved = solve_frame(work, places, lines, 0.025, (200e9, 0.3), (0, 1, 18, 19), {6: load, 7: load}, pinned, divisions)
    return {"points": {name: {"position": [float(c) for c in places[k]]} | dict(zip(("ux", "uy", "uz"), map(float, moved[k])))
                       for name, k in (("loaded", 7), ("top", 8))}}


@case
def crane_truss(work, scale):
    return crane(work, True, 1)


@case
def crane_frame(work, scale):
    return crane(work, False, round(12 / scale))


@case
def slender_beams(work, scale):
    """보 요소가 아니라 입체로 푼 외팔보. 끝 면의 가장자리가 움직인 거리에서 회전을 잰다."""
    record = {}
    for name, place, build in (("square_end", 0, lambda: [(2, occ.addRectangle(-1, -1, 0, 2, 2))]), ("round_end", 10, lambda: [(2, occ.addDisk(0, 0, 0, 1, 1))])):
        gmsh.clear()
        extruded_quads(0.5 * scale, build(), 100, round(100 / scale))
        occ.synchronize()
        model = CcxModel(100e9, 0.3)
        model.fix(model.pick(on(Z, 0)), (1, 2, 3))
        model.add_force(flat(Z, 100), (1.0, 0, 0))
        model.add_torque(flat(Z, 100), (0, 0, 1e-3), (0, 0, 0.1))
        fields = model.solve_static(work)
        middle, right, left = (model.at(fields, (x * MM, 0, 0.1)) for x in (0, 0.999, -0.999))
        record[name] = {"position": [0.0, place * MM, 0.1], "ux": middle["ux"], "ry": (left["uz"] - right["uz"]) / (1.998 * MM), "rz": (right["uy"] - left["uy"]) / (1.998 * MM)}
    return {"points": record}


def shell_points(model, fields, **places):
    """이름 => (자리, 변위 성분, [(층, 면, 응력 성분)])."""
    record = {}
    for name, (place, components, stresses) in places.items():
        displacement, layers = model.center(fields, np.array(place, float))
        values = {key: float(displacement["xyz".index(key[1])]) for key in components}
        for layer, side, keys in stresses:
            values |= stress_fields(layers, layer, side, keys)
        record[name] = {"position": [float(value) for value in place]} | values
    return {"points": record}


@case
def rc_wall_2d(work, scale):
    """FreeCAD의 철근 콘크리트 벽: 다리 두 개 위의 벽 4 × 2 m, 두께 0.15 m, 윗변에 1 MN."""
    size = 0.1 if scale > 1 else 0.1 / 3
    model = ShellModel()
    model.materials["CONCRETE"] = "*ELASTIC\n32e9, 0.17"
    grid = lambda first, last: np.linspace(first, last, round((last - first) / size) + 1)
    for (x0, x1), (y0, y1) in (((0, 0.5), (-2, 0)), ((3.5, 4), (-2, 0)), ((0, 4), (0, 2))):
        model.add_grid("WALL", lambda u, v: (u, v, 0.0), grid(x0, x1), grid(y0, y1), [(0.15, "CONCRETE")])
    model.fixed = [(model.pick(lambda p: p[1] < -2 + 1e-6), (1, 2, 3, 4, 5, 6)), (model.pick(lambda p: True), (3,))]
    # 윗변의 고른 힘: 2차 변의 절점에 1/6, 4/6, 1/6
    count = round(4 / size)
    share = lambda x: 4 / 6 if round(2 * x / size) % 2 else (1 if 0 < round(x / size) < count else 0.5) * 2 / 6
    loads = "*CLOAD\n" + "".join(f"{node + 1}, 2, {-1e6 / count * share(model.nodes[node][0])}\n" for node in model.pick(lambda p: p[1] > 2 - 1e-6))
    fields = model.solve(work, loads)
    plane = ("xx", "yy", "xy")
    return shell_points(model, fields, middle=((2.05, 0.05, 0), ("uy",), [(1, "t", plane)]), top=((2.05, 1.95, 0), ("uy",), [(1, "t", plane)]),
                        shear=((0.75, 0.95, 0), ("ux", "uy"), [(1, "t", plane)]), leg=((0.25, -1.05, 0), ("ux", "uy"), [(1, "t", plane)]))


def one_sided(modulus, limit):
    """CalculiX가 이름으로 알아보는 재료 (COMPRESSION_ONLY, TENSION_ONLY). limit는 반대쪽으로 버티는 가장 큰 응력이다."""
    return f"*USER MATERIAL, CONSTANTS=2\n{modulus}, {limit}"


@case
def rc_cantilever(work, scale):
    """CalculiX 설명서 5.14: 자기 무게를 버티는 길이 10 m, 높이 1 m의 철근 콘크리트 보."""
    count = 10 if scale > 1 else 30
    model = ShellModel()
    model.materials["COMPRESSION_ONLY"] = one_sided(1.4e10, 1e4) + "\n*DENSITY\n2350"
    model.materials["STEEL"] = "*ELASTIC\n210e9, 0.3\n*DENSITY\n7800"
    layers = [(0.1, "COMPRESSION_ONLY")] * 9 + [(0.01, "STEEL"), (0.09, "COMPRESSION_ONLY")]
    model.add_grid("BEAM", lambda u, v: (u, v, 0.0), np.linspace(0, 10, count + 1), np.linspace(0, 1, count // 10 + 1), layers)
    model.fixed = [(model.pick(lambda p: p[0] < 1e-6), (1, 2, 3, 4, 5, 6))]
    fields = model.solve(work, "*DLOAD\nEALL, GRAV, 9.81, 0, 0, -1\n", nonlinear=True)
    stress = [(2, "t", ("xx",)), (11, "b", ("xx",))]
    record = shell_points(model, fields, near=((0.5, 0.5, 0), ("uz",), stress), quarter=((2.5, 0.5, 0), ("uz",), stress), far=((9.5, 0.5, 0), ("uz",), []))
    # 케이스는 아래쪽 콘크리트를 한 층 (셋째 층)으로 적는다.
    for name in ("near", "quarter"):
        record["points"][name]["3b_xx"] = record["points"][name].pop("11b_xx")
    return record


@case
def wrinkled_sheet(work, scale):
    """CalculiX 설명서 5.15: 229 mm 네모 막 (두께 0.0762 mm)의 한 변을 변을 따라 1 mm 민다. 막은 당기는 힘만 버틴다."""
    count, side = (11 if scale > 1 else 33), 0.229
    model = ShellModel("S8")
    model.materials["TENSION_ONLY"] = one_sided(3790e6, 1e4)
    grid = np.linspace(0, side, count + 1)
    model.add_grid("SHEET", lambda u, v: (u, v, 0.0), grid, grid, [(0.0762e-3, "TENSION_ONLY")])
    moved = model.pick(lambda p: p[0] > side - 1e-9)
    model.fixed = [(model.pick(lambda p: p[0] < 1e-9), (1, 2, 3)), (moved, (1, 3)), (model.pick(lambda p: True), (3,))]
    fields = model.solve(work, "*BOUNDARY\n" + "".join(f"{node + 1}, 2, 2, -1e-3\n" for node in moved), nonlinear=True)
    at = lambda i, j: ((i + 0.5) * side / 11, (j + 0.5) * side / 11, 0.0)
    plane = [(1, "t", ("xx", "yy", "xy"))]
    return shell_points(model, fields, middle=(at(5, 5), ("ux", "uy"), plane), low=(at(5, 2), ("ux", "uy"), plane), high=(at(2, 7), ("ux", "uy"), plane))


@case
def crossed_tubes(work, scale):
    """FreeCAD의 constraint_contact_shell_shell: 직각으로 엇갈린 두 관 (반지름 25 mm, 두께 0.5 mm)이 0.5 mm 떨어져 있다가 닿는다."""
    size = 0.0125 * scale / 1.6
    radius, thickness = 0.025, 0.5e-3
    around, along = 4 * round(2 * math.pi * radius / size / 4), 20 * max(1, round(0.5 / size / 20))
    model = ShellModel()
    model.materials["ALUMINUM"] = "*ELASTIC\n72e9, 0.3"
    angles, lengths = np.linspace(0, 2 * math.pi, around + 1), np.linspace(0, 0.5, along + 1)
    model.add_grid("LOWER", lambda a, z: (radius * math.sin(-a), radius * math.cos(a), z), angles, lengths, [(thickness, "ALUMINUM")])
    model.add_grid("UPPER", lambda a, x: (x - 0.025, 0.051 + radius * math.cos(a), 0.475 + radius * math.sin(a)), angles, lengths, [(thickness, "ALUMINUM")])
    model.fixed = [(model.pick(lambda p: p[2] < 1e-9), (1, 2, 3)), (model.pick(lambda p: p[0] > 0.475 - 1e-9), (1, 2, 3))]
    load = np.array((0.0, 0.076, 0.475))
    loaded, touching, end = (model.pick(lambda p: np.linalg.norm(p - place) < 1e-7)[0] for place in (load, load - (0, 0.05, 0), np.array((0.475 - 0.25, 0.076, 0.475))))
    moved, reactions, _ = model.solve(work, f"*CLOAD\n{loaded + 1}, 2, -500\n", contact=("LOWER", "UPPER", 1e15))
    record = {name: {"position": [round(float(value), 9) for value in model.nodes[node]], "uy": float(moved[node][1])}
              for name, node in (("loaded", loaded), ("touching", touching), ("middle", end))}
    held = sum(reactions[node] for node in model.pick(lambda p: p[2] < 1e-9))
    return {"points": record, "supports": {"fixed 1": [float(value) for value in held]}}


# ---------------------------------------------------------------- 실행과 기록

SECTION_KINDS = {"area": "area", "normal_force": "force", "shear_force": "force", "torsion": "moment", "bending": "moment"}


def numbers(record):
    if "points" in record:
        found = {(name, key): value for name, point in record["points"].items() for key, value in point.items() if key != "position"}
        return found | {(name, key): value for name, section in record.get("sections", {}).items() for key, value in section.items()}
    return {(kind, k): value for kind, values in record.items() for k, value in enumerate(values)}


def change(fine, coarse):
    """두 격자의 값이 다른 비율 가운데 가장 큰 것. 점마다 작은 성분은 그 예제의 같은 종류 (변위, 응력)의 가장 큰 값에 견준다."""
    fine, coarse = numbers(fine), numbers(coarse)
    kind = lambda key: SECTION_KINDS[key[1]] if key[1] in SECTION_KINDS else "u" if str(key[1]).startswith("u") else "r" if str(key[1]).startswith("r") else "s"
    largest = {}
    for key, value in fine.items():
        largest[kind(key)] = max(largest.get(kind(key), 0.0), abs(value))
    return max(abs(fine[key] - coarse[key]) / (largest[kind(key)] if isinstance(key[1], str) else abs(fine[key])) for key in fine)


def toml_block(name, record, difference, node_count):
    text = f"[{name}]\nchange = {difference:.1e}\nnodes = {node_count}\n"
    for key in ("frequencies", "load_factors"):
        if key in record:
            text += f"{key} = [{', '.join(f'{value:.6g}' for value in record[key])}]\n"
    for point, values in record.get("points", {}).items():
        fields = [f"position = {values['position']}"] + [f"{key} = {value:.6g}" for key, value in values.items() if key != "position"]
        text += f"points.{point} = {{ {', '.join(fields)} }}\n"
    for section, values in record.get("sections", {}).items():
        text += f"sections.{section} = {{ {', '.join(f'{key} = {value:.6g}' for key, value in values.items())} }}\n"
    return text


def main(names):
    gmsh.initialize()
    gmsh.option.setNumber("General.Verbosity", 1)
    if names == ["--shapes"]:
        write_shapes()
        return
    for name in names or CASES:
        records = []
        for scale in (1.6, 1.0):
            gmsh.clear()
            gmsh.model.mesh.removeSizeCallback()
            with tempfile.TemporaryDirectory() as folder:
                records.append(CASES[name](f"{folder}/job", scale))
            node_count = len(gmsh.model.mesh.getNodes()[0])
        print(toml_block(name, records[1], change(records[1], records[0]), node_count), flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
