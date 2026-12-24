"""막대 (보, 트러스)로만 된 구조를 CalculiX로 푸는 작은 틀. 길이는 m, 힘은 N이다."""
import os
import subprocess

import numpy as np


def solve_frame(path, points, lines, diameter, material, fixed, forces, pinned, divisions):
    """둥근 막대의 뼈대를 풀어 점마다의 변위 (N×3)를 돌려준다.

    points는 (N, 3) 좌표, lines는 점 번호 (0부터)의 쌍, forces는 점 번호 => 힘이다.
    pinned면 트러스 요소 (T3D2)를 막대마다 하나, 아니면 2차 보 요소 (B32R)를 막대마다 divisions개 쓴다.
    """
    nodes = [np.array(point, float) for point in points]
    elements = []
    for first, last in lines:
        steps = 1 if pinned else 2 * divisions
        chain = [first]
        for step in range(1, steps):
            nodes.append(nodes[first] + (nodes[last] - nodes[first]) * step / steps)
            chain.append(len(nodes) - 1)
        chain.append(last)
        elements += [chain] if pinned else [chain[k:k + 3] for k in range(0, steps, 2)]
    area = np.pi * diameter**2 / 4
    with open(path + ".inp", "w") as deck:
        deck.write("*NODE, NSET=NALL\n" + "".join("%d, %.12e, %.12e, %.12e\n" % (k + 1, *node) for k, node in enumerate(nodes)))
        deck.write(f"*ELEMENT, TYPE={'T3D2' if pinned else 'B32R'}, ELSET=EALL\n")
        deck.write("".join(f"{k + 1}, {', '.join(str(node + 1) for node in chain)}\n" for k, chain in enumerate(elements)))
        deck.write(f"*MATERIAL, NAME=M\n*ELASTIC\n{material[0]}, {material[1]}\n")
        if pinned:
            deck.write(f"*SOLID SECTION, ELSET=EALL, MATERIAL=M\n{area}\n")
        else:
            deck.write(f"*BEAM SECTION, ELSET=EALL, MATERIAL=M, SECTION=CIRC\n{diameter}, {diameter}\n0.267, 0.534, 0.802\n")
        deck.write("*BOUNDARY\n" + "".join(f"{point + 1}, 1, {3 if pinned else 6}\n" for point in fixed))
        deck.write("*STEP\n*STATIC\n*CLOAD\n")
        deck.write("".join(f"{point + 1}, {axis + 1}, {value}\n" for point, force in forces.items() for axis, value in enumerate(force) if value))
        deck.write("*NODE PRINT, NSET=NALL\nU\n*NODE FILE, OUTPUT=2D\nU\n*END STEP\n")
    result = subprocess.run(["ccx", "-i", path], capture_output=True, text=True, cwd=os.path.dirname(path) or ".", timeout=600)
    if "Job finished" not in result.stdout or "*ERROR" in result.stdout:
        raise RuntimeError(result.stdout[-3000:])
    displacements = np.zeros((len(points), 3))
    for row in open(path + ".dat"):
        fields = row.split()
        if len(fields) == 4 and fields[0].isdigit() and int(fields[0]) <= len(points):
            displacements[int(fields[0]) - 1] = [float(value) for value in fields[1:]]
    return displacements
