# 볼트 머리 밑의 응력 기준 (보고서 191). 축대칭 볼트를 판에 걸고 10 kN으로 당긴다.
# 쓰는 법: python axisymmetric_bolt.py <이름> <둥글기 반지름 mm, 0이면 모서리> <모서리의 요소 mm>
# gmsh와 numpy, 명령 ccx가 있어야 한다. 단위는 mm, N, MPa.
import math
import subprocess
import sys

import gmsh
import numpy as np

SHANK, HOLE, HEAD, PLATE = 5.0, 5.5, 8.0, 15.0  # 반지름
BOTTOM, SEAT, TOP = -8.0, 8.0, 14.0  # 높이: 볼트의 아래 끝, 머리 밑면, 머리 끝
FORCE = 10000.0
COARSE = 1.0


def near(a, b):
    return abs(a - b) < 1e-6


def add_surface(corners, fillet_center=None, arc_start=None):
    """꼭짓점 (r, z, 요소 크기)을 이은 면. arc_start 다음 변은 둥글기다."""
    geometry = gmsh.model.geo
    points = [geometry.addPoint(r, z, 0, size) for r, z, size in corners]
    lines = []
    for i, start in enumerate(points):
        end = points[(i + 1) % len(points)]
        if i == arc_start:
            center = geometry.addPoint(*fillet_center[:2], 0, fillet_center[2])
            lines.append(geometry.addCircleArc(start, center, end))
        else:
            lines.append(geometry.addLine(start, end))
    return geometry.addPlaneSurface([geometry.addCurveLoop(lines)]), points


def make_mesh(radius, size):
    bolt = [(0, BOTTOM, COARSE), (SHANK, BOTTOM, COARSE)]
    if radius > 0:
        bolt += [(SHANK, SEAT - radius, size), (SHANK + radius, SEAT, size), (HOLE, SEAT, size)]
    else:
        bolt += [(SHANK, SEAT, size), (HOLE, SEAT, max(size, 0.05))]
    bolt += [(HEAD, SEAT, 0.2), (HEAD, TOP, COARSE), (0, TOP, COARSE), (0, SEAT, 0.5)]
    plate = [(HOLE, 0, COARSE), (PLATE, 0, COARSE), (PLATE, SEAT, COARSE), (HEAD, SEAT, 0.2), (HOLE, SEAT, max(size, 0.05))]
    center = (SHANK + radius, SEAT - radius, size)
    bolt_surface, points = add_surface(bolt, center, 2 if radius > 0 else None)
    plate_surface, _ = add_surface(plate)
    gmsh.model.geo.synchronize()
    # 모서리에서 멀어질수록 요소가 천천히 커진다.
    field = gmsh.model.mesh.field
    distance = field.add("Distance")
    field.setNumbers(distance, "PointsList", points[2:4] if radius > 0 else points[2:3])
    growth = field.add("MathEval")
    field.setString(growth, "F", f"{size}+0.15*F{distance}")
    field.setAsBackgroundMesh(growth)
    gmsh.model.mesh.generate(2)
    gmsh.model.mesh.setOrder(2)
    tags, coordinates, _ = gmsh.model.mesh.getNodes()
    nodes = {int(tag): (coordinates[3 * i], coordinates[3 * i + 1]) for i, tag in enumerate(tags)}
    return nodes, triangles(bolt_surface, nodes), triangles(plate_surface, nodes)


def triangles(surface, nodes):
    """{요소 번호: 절점 6개}. 절점은 반시계 방향으로 돈다."""
    _, tags, node_tags = gmsh.model.mesh.getElements(2, surface)
    result = {}
    for tag, corner in zip(tags[0], np.array(node_tags[0], int).reshape(-1, 6)):
        a, b, c = [nodes[n] for n in corner[:3]]
        is_left = (b[0] - a[0]) * (c[1] - a[1]) > (b[1] - a[1]) * (c[0] - a[0])
        result[int(tag)] = corner if is_left else corner[[0, 2, 1, 5, 4, 3]]
    return result


def element_faces(nodes, elements, is_on_face):
    faces = []
    for tag, corner in elements.items():
        for k in range(3):
            if is_on_face(nodes[corner[k]]) and is_on_face(nodes[corner[(k + 1) % 3]]):
                faces.append((tag, k + 1))
    return faces


def input_lines(nodes, bolt, plate):
    used = sorted({int(n) for corner in [*bolt.values(), *plate.values()] for n in corner})
    plate_nodes = {int(n) for corner in plate.values() for n in corner}
    head = element_faces(nodes, bolt, lambda p: near(p[1], SEAT) and p[0] > HOLE - 1e-6)
    seat = element_faces(nodes, plate, lambda p: near(p[1], SEAT) and p[0] < HEAD + 1e-6)
    pulled = element_faces(nodes, bolt, lambda p: near(p[1], BOTTOM))
    lines = ["*NODE,NSET=ALL"]
    lines += [f"{n},{nodes[n][0]:.10f},{nodes[n][1]:.10f},0" for n in used]
    for name, elements in (("BOLT", bolt), ("PLATE", plate)):
        lines.append(f"*ELEMENT,TYPE=CAX6,ELSET={name}")
        lines += [",".join(map(str, [tag, *corner])) for tag, corner in elements.items()]
    lines += ["*NSET,NSET=AXIS"] + [f"{n}," for n in used if near(nodes[n][0], 0)]
    lines += ["*NSET,NSET=BOTTOM"] + [f"{n}," for n in sorted(plate_nodes) if near(nodes[n][1], 0)]
    lines += ["*SURFACE,NAME=HEAD,TYPE=ELEMENT"] + [f"{tag},S{k}" for tag, k in head]
    lines += ["*SURFACE,NAME=SEAT,TYPE=ELEMENT"] + [f"{tag},S{k}" for tag, k in seat]
    lines += ["*MATERIAL,NAME=STEEL", "*ELASTIC", "210000,0.3"]
    lines += [f"*SOLID SECTION,ELSET={name},MATERIAL=STEEL" for name in ("BOLT", "PLATE")]
    lines += ["*SURFACE INTERACTION,NAME=TOUCH", "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR", "3e6"]
    lines += ["*CONTACT PAIR,INTERACTION=TOUCH,TYPE=SURFACE TO SURFACE", "SEAT,HEAD"]
    lines += ["*BOUNDARY", "AXIS,1,1", "BOTTOM,2,2", "*STEP,INC=100", "*STATIC", "1,1", "*DLOAD"]
    lines += [f"{tag},P{k},{-FORCE / (math.pi * SHANK**2)}" for tag, k in pulled]
    return lines + ["*NODE FILE", "U", "*EL FILE", "S", "*END STEP"]


def read_results(path):
    values = {"STRESS": {}, "DISP": {}}
    mode = None
    with open(path) as results:
        for line in results:
            if line.startswith(" -4"):
                mode = line.split()[1]
            elif line.startswith(" -3"):
                mode = None
            elif line.startswith(" -1") and mode in values:
                count = (len(line.rstrip()) - 13) // 12
                values[mode][int(line[3:13])] = [float(line[13 + 12 * i:25 + 12 * i]) for i in range(count)]
    return values["STRESS"], values["DISP"]


def von_mises(stress):
    xx, yy, zz, xy, yz, zx = stress
    return math.sqrt(((xx - yy)**2 + (yy - zz)**2 + (zz - xx)**2) / 2 + 3 * (xy**2 + yz**2 + zx**2))


def main():
    name, radius, size = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    nodes, bolt, plate = make_mesh(radius, size)
    with open(name + ".inp", "w") as output:
        output.write("\n".join(input_lines(nodes, bolt, plate)) + "\n")
    subprocess.run(["ccx", name], check=True, capture_output=True)
    stresses, displacements = read_results(name + ".frd")
    bolt_nodes = {int(n) for corner in bolt.values() for n in corner} & stresses.keys()
    highest = max(bolt_nodes, key=lambda n: von_mises(stresses[n]))
    head = min(bolt_nodes, key=lambda n: math.dist(nodes[n], (0, TOP)))
    print(f"{name}: 최대 {von_mises(stresses[highest]):.1f} MPa, 자리 r = {nodes[highest][0]:.2f}, z = {nodes[highest][1]:.2f} mm, 머리 끝 {1000 * displacements[head][1]:.3f} µm")
    for z in (4, 6, 7):
        side = min(bolt_nodes, key=lambda n: math.dist(nodes[n], (SHANK, z)))
        print(f"  표면 z = {nodes[side][1]:.2f}: {von_mises(stresses[side]):.1f} MPa")


main()
