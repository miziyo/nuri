"""laplacianFoam/flange 튜토리얼의 겉면에서 Nuri가 읽을 STL과, 가는 OpenFOAM 기준에 쓸 사면체 격자를 만든다.

쓰임: python flange_mesh.py <ansysToFoam을 돌린 케이스> <출력 STL> <출력 msh>    (numpy, tetgen 필요)
STL은 튜토리얼 격자의 겉면 그대로다. msh는 겉면 삼각형을 4개로 나누고 안쪽을 사면체 (0.03 mm³ 이하)로 채운 것이다.
"""
import re
import struct
import sys

import numpy as np
import tetgen

LARGEST_TETRAHEDRON_MM3 = 0.03


def read_surface(case):
    """겉면의 꼭짓점 (m), 삼각형, 삼각형마다의 면 묶음 번호 (patch1 = 1)."""
    mesh = f"{case}/constant/polyMesh"
    number = r"([-\d.e+]+)"
    points = np.array(re.findall(rf"^\({number} {number} {number}\)", open(f"{mesh}/points").read(), re.M), float)
    faces = [[int(n) for n in text.split()] for text in re.findall(r"^\d+\(([\d ]+)\)", open(f"{mesh}/faces").read(), re.M)]
    patches = re.findall(r"\w+\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", open(f"{mesh}/boundary").read())
    triangles, tags = [], []
    for tag, (count, start) in enumerate(patches, 1):
        for face in faces[int(start):int(start) + int(count)]:
            # 변환한 격자에는 꼭짓점을 되풀이하는 찌그러진 면이 있다.
            face = [node for n, node in enumerate(face) if node != face[n - 1]]
            for n in range(1, len(face) - 1):
                triangles.append((face[0], face[n], face[n + 1]))
                tags.append(tag)
    used = sorted({node for triangle in triangles for node in triangle})
    position = {node: n for n, node in enumerate(used)}
    return points[used], np.array([[position[node] for node in triangle] for triangle in triangles]), np.array(tags)


def split_triangles(points, triangles, tags):
    points, middles, smaller = [tuple(point) for point in points], {}, []

    def middle(a, b):
        key = (min(a, b), max(a, b))
        if key not in middles:
            middles[key] = len(points)
            points.append(tuple((np.array(points[a]) + np.array(points[b])) / 2))
        return middles[key]

    for a, b, c in triangles:
        ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
        smaller += [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]
    return np.array(points), np.array(smaller), np.repeat(tags, 4)


def write_stl(path, points, triangles):
    with open(path, "wb") as file:
        file.write(b"laplacianFoam flange surface".ljust(80) + struct.pack("<I", len(triangles)))
        for triangle in triangles:
            corners = points[triangle]
            normal = np.cross(corners[1] - corners[0], corners[2] - corners[0])
            normal /= max(np.linalg.norm(normal), 1e-300)
            file.write(struct.pack("<12fH", *normal, *corners.ravel(), 0))


def write_msh(path, points, triangles, tags, tetrahedra):
    with open(path, "w") as file:
        names = "".join(f'2 {n} "patch{n}"\n' for n in range(1, 5))
        file.write(f'$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$PhysicalNames\n5\n{names}3 5 "body"\n$EndPhysicalNames\n')
        file.write(f"$Nodes\n{len(points)}\n")
        for n, point in enumerate(points, 1):
            file.write("%d %.9g %.9g %.9g\n" % (n, *point))
        file.write(f"$EndNodes\n$Elements\n{len(triangles) + len(tetrahedra)}\n")
        for n, (triangle, tag) in enumerate(zip(triangles, tags), 1):
            file.write("%d 2 2 %d %d %d %d %d\n" % (n, tag, tag, *(triangle + 1)))
        for n, cell in enumerate(tetrahedra, len(triangles) + 1):
            file.write("%d 4 2 5 5 %d %d %d %d\n" % (n, *(cell + 1)))
        file.write("$EndElements\n")


def main(case, stl, msh):
    points, triangles, tags = read_surface(case)
    write_stl(stl, points, triangles)
    points, triangles, tags = split_triangles(points, triangles, tags)
    # 겉면의 삼각형을 그대로 두고 (nobisect) 안쪽만 채운다. 작은 수에서 생기는 반올림 오차를 피하려고 mm로 바꾼다.
    filled = tetgen.TetGen(points * 1000, triangles).tetrahedralize(plc=True, nobisect=True, quality=True, minratio=1.5,
                                                                    maxvolume=LARGEST_TETRAHEDRON_MM3, order=1)
    nodes, tetrahedra = filled[0], filled[1]
    assert np.allclose(nodes[:len(points)], points * 1000)
    write_msh(msh, nodes / 1000, triangles, tags, tetrahedra)


main(*sys.argv[1:4])
