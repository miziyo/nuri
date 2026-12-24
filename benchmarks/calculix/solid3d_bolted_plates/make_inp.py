"""볼트 두 개로 조인 판 (examples/cad/bolted_plates.toml, y로 자른 절반)의 CalculiX 입력을 만든다.

사용법: python3 make_inp.py <plan.msh> <z 요소 크기 mm> <출력.inp> [접촉 강성 MPa/mm, 기본 1e6]
길이는 mm, 힘은 N, 응력은 MPa다. 여기의 y = 0이 조립품의 y = 20 mm다.
"""
import math
import sys

E, NU, FRICTION = 210e3, 0.3, 0.2
SHANK, HOLE, HEAD, NUT, PLATE_END = 5.0, 5.5, 8.0, 8.5, 100.0
PRELOAD, PULL = 10e3, 1000.0  # 볼트마다 조이는 힘과 위 판을 당기는 힘 (절반이 아닌 전체)
AXES = {"1": 20.0, "2": 80.0}
# 부품마다 z의 범위와, 축에서 잰 거리의 범위. 볼트와 너트는 r = 5 mm에서 절점을 함께 쓴다 (붙임).
LEVELS = [-12.0, -8.0, 0.0, 8.0, 16.0, 22.0]

plan_path, size, path = sys.argv[1], float(sys.argv[2]), sys.argv[3]
stiffness = float(sys.argv[4]) if len(sys.argv) > 4 else 1e6


def read_plan(name):
    lines = open(name, encoding="ascii").read().split("\n")
    start = lines.index("$Nodes")
    points = {}
    for line in lines[start + 2:start + 2 + int(lines[start + 1])]:
        number, x, y, _ = line.split()
        points[int(number)] = (float(x), float(y))
    start = lines.index("$Elements")
    faces = []
    for line in lines[start + 2:start + 2 + int(lines[start + 1])]:
        row = [int(word) for word in line.split()]
        if row[1] in (9, 16):  # 6절점 삼각형, 8절점 사각형
            face = row[3 + row[2]:]
            corners = len(face) // 2
            area = sum(points[face[a]][0] * points[face[(a + 1) % corners]][1] - points[face[(a + 1) % corners]][0] * points[face[a]][1]
                       for a in range(corners))
            if area < 0:  # 반시계 방향으로 돌린다
                face = face[corners - 1::-1] + [face[corners + (a % corners)] for a in range(corners - 2, -2, -1)]
            faces.append(face)
    return points, faces


points, faces = read_plan(plan_path)
zs = [LEVELS[0]]
for a, b in zip(LEVELS, LEVELS[1:]):
    count = 2 * max(1, round((b - a) / size))
    zs += [a + (b - a) * k / count for k in range(1, count + 1)]


def parts_at(face, z):
    corners = len(face) // 2
    x = sum(points[n][0] for n in face[:corners]) / corners
    y = sum(points[n][1] for n in face[:corners]) / corners
    side = min(AXES, key=lambda name: abs(AXES[name] - x))
    r = math.hypot(x - AXES[side], y)
    if r < SHANK and z < 16 or r < HEAD and z > 16:
        return "BOLT" + side
    if SHANK < r < NUT and -8 < z < 0:
        return "NUT" + side
    if r > HOLE and 0 < z < 16:
        return "LOWER" if z < 8 else "UPPER"
    return None


# 볼트와 너트는 절점을 함께 쓴다. 다른 부품끼리는 나눈다.
owner = lambda part: part.replace("NUT", "BOLT")
numbers, nodes = {}, {}


def node(part, plan_node, level):
    key = (owner(part), plan_node, level)
    if key not in numbers:
        numbers[key] = len(numbers) + 1
        nodes[numbers[key]] = (*points[plan_node], zs[level])
    return numbers[key]


elements = {"C3D20": [], "C3D15": []}
sets = {name: [] for name in ("LOWER", "UPPER", "BOLT1", "BOLT2", "NUT1", "NUT2")}
surfaces = {name: [] for name in ("CUT1", "CUT2", "LOWER_TOP", "LOWER_BOTTOM", "UPPER_TOP", "UPPER_BOTTOM", "HEAD1", "HEAD2", "NUT1_TOP", "NUT2_TOP")}
pulled = []
number = 0
cut_level = min(range(0, len(zs), 2), key=lambda k: abs(zs[k] - 8.0))
for level in range(0, len(zs) - 1, 2):
    for face in faces:
        part = parts_at(face, zs[level + 1])
        if part is None:
            continue
        number += 1
        corners = len(face) // 2
        ring = lambda k, ids: [node(part, n, level + k) for n in ids]
        elements["C3D20" if corners == 4 else "C3D15"].append(
            [number] + ring(0, face[:corners]) + ring(2, face[:corners]) + ring(0, face[corners:]) + ring(2, face[corners:]) + ring(1, face[:corners]))
        sets[part].append(number)
        low, high = zs[level], zs[level + 2]
        for name, is_there, side in (("LOWER_BOTTOM", part == "LOWER" and low == 0, "S1"), ("LOWER_TOP", part == "LOWER" and high == 8, "S2"),
                                     ("UPPER_BOTTOM", part == "UPPER" and low == 8, "S1"), ("UPPER_TOP", part == "UPPER" and high == 16, "S2")):
            if is_there:
                surfaces[name].append(f"{number}, {side}")
        center = AXES.get(part[-1])
        if center is not None:
            r = min(math.hypot(points[n][0] - center, points[n][1]) for n in face[corners:])
            if part.startswith("NUT") and high == 0:
                surfaces[part + "_TOP"].append(f"{number}, S2")
            if part.startswith("BOLT") and low == 16 and r > SHANK - 1e-6:
                surfaces["HEAD" + part[-1]].append(f"{number}, S1")
            if part.startswith("BOLT") and level == cut_level:
                surfaces["CUT" + part[-1]].append(f"{number}, S1")
        if part == "UPPER":
            for a in range(corners):
                if abs(points[face[a]][0] - PLATE_END) < 1e-9 and abs(points[face[(a + 1) % corners]][0] - PLATE_END) < 1e-9:
                    pulled.append(f"{number}, P{a + 3}, {-PULL / (40.0 * 8.0):.10g}")

PRETENSION = {name: len(nodes) + 1 + a for a, name in enumerate(AXES)}


def numbered(items, per_line=12):
    return "\n".join(", ".join(map(str, items[a:a + per_line])) for a in range(0, len(items), per_line))


def element_lines(items):
    return "\n".join(", ".join(map(str, item[:11])) + ",\n" + ", ".join(map(str, item[11:])) for item in items)


where = lambda test: [n for n, x in nodes.items() if test(x)]
fixed = where(lambda x: abs(x[0]) < 1e-9 and x[2] <= 8 + 1e-9)
fixed = [n for n in fixed if n in {numbers[key] for key in numbers if key[0] == "LOWER"}]
pairs = [("UPPER_BOTTOM", "LOWER_TOP"), ("HEAD1", "UPPER_TOP"), ("HEAD2", "UPPER_TOP"), ("NUT1_TOP", "LOWER_BOTTOM"), ("NUT2_TOP", "LOWER_BOTTOM")]
output = "*NODE PRINT, NSET=PRE\nU, RF\n" + "".join(f"*CONTACT PRINT, SLAVE={a}, MASTER={b}\nCF\n" for a, b in pairs)
output += "*NODE FILE\nU\n*EL FILE\nS\n*CONTACT FILE\nCDIS, CSTR\n"
with open(path, "w", encoding="ascii") as out:
    out.write("*NODE, NSET=ALL\n")
    for n, x in nodes.items():
        out.write(f"{n}, {x[0]:.10g}, {x[1]:.10g}, {x[2]:.10g}\n")
    out.write("*NODE, NSET=PRE\n" + "".join(f"{n}, 0, 0, 0\n" for n in PRETENSION.values()))
    for kind, items in elements.items():
        if items:
            out.write(f"*ELEMENT, TYPE={kind}, ELSET={kind}\n{element_lines(items)}\n")
    for name, members in sets.items():
        out.write(f"*ELSET, ELSET={name}\n{numbered(members)}\n")
    symmetric = where(lambda x: abs(x[1]) < 1e-9)
    out.write(f"*NSET, NSET=SYMMETRY\n{numbered(symmetric)}\n*NSET, NSET=FIXED\n{numbered(fixed)}\n")
    for name, members in surfaces.items():
        out.write(f"*SURFACE, NAME={name}, TYPE=ELEMENT\n" + "\n".join(members) + "\n")
    out.write(f"*MATERIAL, NAME=STEEL\n*ELASTIC\n{E}, {NU}\n")
    for kind, items in elements.items():
        if items:
            out.write(f"*SOLID SECTION, ELSET={kind}, MATERIAL=STEEL\n")
    for name, n in PRETENSION.items():
        out.write(f"*PRE-TENSION SECTION, SURFACE=CUT{name}, NODE={n}\n0, 0, -1\n")
    out.write(f"*SURFACE INTERACTION, NAME=RUB\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n{stiffness}\n*FRICTION\n{FRICTION}, {stiffness / 10}\n")
    for slave, master in pairs:
        out.write(f"*CONTACT PAIR, INTERACTION=RUB, TYPE=SURFACE TO SURFACE\n{slave}, {master}\n")
    out.write("*BOUNDARY\nSYMMETRY, 2, 2\nFIXED, 1, 3\n")
    # 힘으로 바로 조이면 처음에 부품이 서로 밀지 않아 풀이가 발산한다. 먼저 정한 길이만큼 조인다.
    out.write("*STEP, INC=200\n*STATIC\n0.5, 1.\n*BOUNDARY\n" + "".join(f"{n}, 1, 1, 0.01\n" for n in PRETENSION.values()) + "*END STEP\n")
    out.write("*STEP, INC=200\n*STATIC\n0.5, 1.\n*BOUNDARY, OP=NEW\nSYMMETRY, 2, 2\nFIXED, 1, 3\n*CLOAD\n")
    out.write("".join(f"{n}, 1, {PRELOAD / 2}\n" for n in PRETENSION.values()) + output + "*END STEP\n")
    out.write("*STEP, INC=200\n*STATIC\n0.5, 1.\n*BOUNDARY, FIXED\n" + "".join(f"{n}, 1, 1\n" for n in PRETENSION.values()))
    out.write("*CLOAD, OP=NEW\n*DLOAD\n" + "\n".join(pulled) + f"\n{output}*END STEP\n")
print(f"nodes {len(nodes)}, elements {number} ({len(elements['C3D15'])} wedges), cut at z = {zs[cut_level]}, "
      + ", ".join(f"{name} {len(members)}" for name, members in surfaces.items()) + f", pulled {len(pulled)}, fixed {len(fixed)}")
