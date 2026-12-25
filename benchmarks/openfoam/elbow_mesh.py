# icoFoam/elbow의 삼각형 격자를 가늘게 나눠 Gmsh 2.2 형식으로 쓴다. 한 번 나누면 삼각형 하나가 넷이 되고, 굽은 벽의 새 점은 원 위에 놓는다.
# 쓰임: python3 -I elbow_mesh.py <constant/polyMesh 폴더> <나누는 횟수> <출력 .msh>
import re
import sys

import numpy as np

folder, levels, output = sys.argv[1], int(sys.argv[2]), sys.argv[3]
BEND_CENTER, BEND_RADII, SIDES = 32.0, (16.0, 32.0), "frontAndBackPlanes"


def read(name):
    with open(f"{folder}/{name}") as file:
        return file.read()


points = np.array([[float(v) for v in m.split()] for m in re.findall(r"^\(([-\d.e+ ]+)\)$", read("points"), re.M)])
faces = [[int(v) for v in (a or b).split()] for a, b in re.findall(r"^4\(([\d ]+)\)|^3\(([\d ]+)\)", read("faces"), re.M)]
patches = {name: range(int(start), int(start) + int(count)) for name, count, start in
           re.findall(r"^\s*([\w-]+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", read("boundary"), re.M)}
front, back = points[:, 2].min(), points[:, 2].max()
nodes, numbers = [], {}


def is_front(i):
    return abs(points[i, 2] - front) < 1e-9


def add(point):
    key = (round(point[0], 7), round(point[1], 7))
    if key not in numbers:
        numbers[key] = len(nodes)
        nodes.append(key)
    return numbers[key]


def on_bend(point):
    dx, dy = point[0] - BEND_CENTER, point[1] - BEND_CENTER
    distance = np.hypot(dx, dy)
    for radius in BEND_RADII:
        if dx > 0 and dy < 0 and abs(distance - radius) < 0.06:
            return BEND_CENTER + dx * radius / distance, BEND_CENTER + dy * radius / distance
    return point


triangles = [[add(points[i]) for i in faces[f]] for f in patches[SIDES] if all(is_front(i) for i in faces[f])]
edges = {name: [tuple(add(points[i]) for i in faces[f] if is_front(i)) for f in numbers_of_faces]
         for name, numbers_of_faces in patches.items() if name != SIDES}
for _ in range(levels):
    walls = {frozenset(edge) for name in ("wall-4", "wall-8") for edge in edges[name]}
    middles = {}

    def middle(a, b):
        key = frozenset((a, b))
        if key not in middles:
            point = ((nodes[a][0] + nodes[b][0]) / 2, (nodes[a][1] + nodes[b][1]) / 2)
            middles[key] = add(on_bend(point) if key in walls else point)
        return middles[key]

    divided = []
    for a, b, c in triangles:
        ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
        divided += [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]
    triangles = divided
    edges = {name: [half for a, b in group for half in ((a, middle(a, b)), (middle(a, b), b))] for name, group in edges.items()}


def counterclockwise(triangle):
    a, b, c = (nodes[i] for i in triangle)
    turn = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return triangle if turn > 0 else (triangle[0], triangle[2], triangle[1])


triangles = [counterclockwise(triangle) for triangle in triangles]
count, names = len(nodes), list(edges) + [SIDES]
# Gmsh의 도형 번호: 2 삼각형, 3 사각형, 6 삼각기둥
elements = [(3, group, (a, b, b + count, a + count)) for group, name in enumerate(edges, 1) for a, b in edges[name]]
for triangle in triangles:
    elements += [(2, len(names), tuple(i + layer * count for i in triangle)) for layer in (0, 1)]
elements += [(6, len(names) + 1, tuple(triangle) + tuple(i + count for i in triangle)) for triangle in triangles]
with open(output, "w") as file:
    file.write(f"$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$PhysicalNames\n{len(names) + 1}\n")
    file.writelines(f'2 {i} "{name}"\n' for i, name in enumerate(names, 1))
    file.write(f'3 {len(names) + 1} "fluid"\n$EndPhysicalNames\n$Nodes\n{2 * count}\n')
    for layer, z in enumerate((front, back)):
        file.writelines(f"{i + layer * count} {x} {y} {z}\n" for i, (x, y) in enumerate(nodes, 1))
    file.write(f"$EndNodes\n$Elements\n{len(elements)}\n")
    file.writelines(f"{i} {shape} 2 {group} {group} {' '.join(str(n + 1) for n in corners)}\n"
                    for i, (shape, group, corners) in enumerate(elements, 1))
    file.write("$EndElements\n")
