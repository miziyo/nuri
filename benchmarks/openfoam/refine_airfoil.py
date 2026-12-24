# simpleFoam/airFoil2D의 2D 사각 격자에서 칸을 네 개로 나누는 일을 되풀이해 gmsh 형식 (msh2)으로 쓴다. aerodynamic_tutorials.sh가 부른다.
# 쓰임: python3 -I refine_airfoil.py <polyMesh가 있는 케이스> <출력 .msh> <나누는 횟수>
import re
import sys

THICKNESS = 0.05
PATCH_TAGS = {"inlet": 1, "outlet": 2, "walls": 3}


def read_list(case, name):
    text = open(f"{case}/constant/polyMesh/{name}").read()
    text = re.sub(r"//.*", "", re.sub(r"/\*.*?\*/", "", text, flags=re.S))
    return re.sub(r"FoamFile\s*\{.*?\}", "", text, flags=re.S)


def read_plane_mesh(case):
    """앞면의 점, 칸 (점 번호 넷), 경계 변 (점 번호 둘 -> 패치 번호)"""
    points = [tuple(map(float, m)) for m in re.findall(r"\(\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s*\)", read_list(case, "points"))]
    face_text = read_list(case, "faces")
    faces = [list(map(int, m.split())) for m in re.findall(r"\d+\s*\(([\d\s]+)\)", face_text[face_text.index("("):])]
    patches = {}
    for match in re.finditer(r"(\w+)\s*\{([^}]*)\}", read_list(case, "boundary")):
        start, count = (int(re.search(key + r"\s+(\d+)", match[2])[1]) for key in ("startFace", "nFaces"))
        patches[match[1]] = faces[start:start + count]
    lowest = min(point[2] for point in points)
    numbers, plane = {}, []

    def plane_number(index):
        x, y = points[index][:2]
        key = (round(x, 7), round(y, 7))
        if key not in numbers:
            numbers[key] = len(plane)
            plane.append((x, y))
        return numbers[key]

    cells = [[plane_number(i) for i in face] for face in patches["frontAndBack"] if all(abs(points[i][2] - lowest) < 1e-6 for i in face)]
    edges = {tuple(sorted({plane_number(i) for i in face})): tag for name, tag in PATCH_TAGS.items() for face in patches[name]}
    return plane, cells, edges


def refine(points, cells, edges):
    middles = {}

    def middle(a, b):
        key = (min(a, b), max(a, b))
        if key not in middles:
            middles[key] = len(points)
            points.append(tuple((points[a][d] + points[b][d]) / 2 for d in range(2)))
        return middles[key]

    new_cells, new_edges = [], {}
    for cell in cells:
        center = len(points)
        points.append(tuple(sum(points[i][d] for i in cell) / 4 for d in range(2)))
        sides = [middle(cell[i], cell[(i + 1) % 4]) for i in range(4)]
        new_cells += [[cell[i], sides[i], center, sides[i - 1]] for i in range(4)]
    for (a, b), tag in edges.items():
        half = middle(a, b)
        new_edges[tuple(sorted((a, half)))] = tag
        new_edges[tuple(sorted((b, half)))] = tag
    return new_cells, new_edges


def write_gmsh(path, points, cells, edges):
    count = len(points)

    def area(cell):
        corners = [points[i] for i in cell]
        return sum(corners[i][0] * corners[(i + 1) % 4][1] - corners[(i + 1) % 4][0] * corners[i][1] for i in range(4))

    elements = [(3, tag, [a + 1, b + 1, b + 1 + count, a + 1 + count]) for (a, b), tag in edges.items()]
    for cell in cells:
        lower = [i + 1 for i in (cell if area(cell) > 0 else cell[::-1])]
        upper = [i + count for i in lower]
        elements += [(3, 4, lower), (3, 4, upper), (5, 5, lower + upper)]
    with open(path, "w") as file:
        file.write('$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$PhysicalNames\n5\n2 1 "inlet"\n2 2 "outlet"\n2 3 "walls"\n2 4 "frontAndBack"\n3 5 "fluid"\n$EndPhysicalNames\n')
        file.write(f"$Nodes\n{2 * count}\n")
        for z, offset in ((0, 1), (THICKNESS, count + 1)):
            file.writelines(f"{number + offset} {x!r} {y!r} {z}\n" for number, (x, y) in enumerate(points))
        file.write(f"$EndNodes\n$Elements\n{len(elements)}\n")
        file.writelines(f"{number} {kind} 2 {tag} {tag} {' '.join(map(str, nodes))}\n" for number, (kind, tag, nodes) in enumerate(elements, 1))
        file.write("$EndElements\n")


case, output, times = sys.argv[1], sys.argv[2], int(sys.argv[3])
points, cells, edges = read_plane_mesh(case)
for _ in range(times):
    cells, edges = refine(points, cells, edges)
write_gmsh(output, points, cells, edges)
print(len(cells), "cells")
