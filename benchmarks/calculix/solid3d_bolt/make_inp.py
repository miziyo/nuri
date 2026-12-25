"""볼트로 조인 판 두 장 (1/4 모형)의 CalculiX 입력을 만든다.

사용법: python3 make_inp.py <요소 크기 mm> <하중 N (전체)> <출력.inp> [<볼트의 항복 강도 MPa> <굳는 기울기 dσ/dε_p MPa>]
항복 강도를 주면 볼트를 소성으로 두고, 하중을 준 뒤에 없애는 단계를 더한다.
길이는 mm, 힘은 N, 응력은 MPa다.
"""
import math
import sys

E, NU = 200e3, 0.3
SHANK, HOLE, HEAD, PLATE = 5.0, 6.0, 9.0, 15.0  # 반지름
HEAD_HEIGHT, PLATE_HEIGHT = 6.0, 10.0
PRELOAD = 20e3

size, load, path = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3]
yield_mpa, hardening_mpa = map(float, sys.argv[4:6]) if len(sys.argv) > 4 else (None, None)


def grid(breaks):
    """구간마다 고르게 나눈 좌표. 요소의 가운데 절점까지 센다 (요소 하나에 두 칸)."""
    values = [breaks[0]]
    for a, b in zip(breaks, breaks[1:]):
        count = 2 * max(1, round((b - a) / size))
        values += [a + (b - a) * k / count for k in range(1, count + 1)]
    return values


CORE = 2.0  # 축 가까이는 r = CORE의 안쪽을 쐐기 요소로 채운다.
rs = [0.0, CORE / 2] + grid([CORE, SHANK, HOLE, HEAD, PLATE])
zs = grid([-HEAD_HEIGHT, 0.0, PLATE_HEIGHT, 2 * PLATE_HEIGHT, 2 * PLATE_HEIGHT + HEAD_HEIGHT])
sectors = 2 * max(4, round(math.pi / 2 * HEAD / size / 1.5))
ts = [math.pi / 2 * k / sectors for k in range(sectors + 1)]

nodes = {}
numbers = {}


def node(i, j, k, side):
    """r, 각도, z 번호의 절점. `side`는 판 사이 면 (z = 10)에서 위 판과 아래 판을 나눈다."""
    key = (i, 0 if i == 0 else j, k, side if (abs(zs[k] - PLATE_HEIGHT) < 1e-9 and rs[i] > SHANK + 1e-9) else "")
    if key not in numbers:
        numbers[key] = len(numbers) + 1
        x, y = rs[i] * math.cos(ts[j]), rs[i] * math.sin(ts[j])
        nodes[numbers[key]] = (0.0 if abs(x) < 1e-12 else x, 0.0 if abs(y) < 1e-12 else y, zs[k])
    return numbers[key]


def part_of(r, z):
    if r < SHANK or (r < HEAD and not 0 < z < 2 * PLATE_HEIGHT):
        return "BOLT"
    if HOLE < r and 0 < z < 2 * PLATE_HEIGHT:
        return "LOWER" if z < PLATE_HEIGHT else "UPPER"
    return None


hexes, wedges = [], []
sets = {"BOLT": [], "LOWER": [], "UPPER": []}
cut, lower_top, upper_bottom = [], [], []
number = 0
for k in range(0, len(zs) - 1, 2):
    for i in range(0, len(rs) - 1, 2):
        part = part_of(rs[i + 1], zs[k + 1])
        if part is None:
            continue
        for j in range(0, sectors, 2):
            number += 1
            n = lambda a, b, c: node(i + a, j + b, k + c, part)
            if i == 0:
                ring = lambda c: [n(0, 0, c), n(2, 0, c), n(2, 2, c)]
                middle = lambda c: [n(1, 0, c), n(2, 1, c), n(1, 2, c)]
                wedges.append([number] + ring(0) + ring(2) + middle(0) + middle(2) + ring(1))
                bottom = "S1"
            else:
                ring = lambda c: [n(0, 0, c), n(2, 0, c), n(2, 2, c), n(0, 2, c)]
                middle = lambda c: [n(1, 0, c), n(2, 1, c), n(1, 2, c), n(0, 1, c)]
                hexes.append([number] + ring(0) + ring(2) + middle(0) + middle(2) + ring(1))
                bottom = "S1"
            sets[part].append(number)
            if part == "BOLT" and abs(zs[k] - PLATE_HEIGHT / 2) < size and abs(zs[k] - cut_z if cut else 0.0) < 1e-9:
                cut_z = zs[k]
                cut.append(f"{number}, {bottom}")
            if part == "UPPER" and abs(zs[k] - PLATE_HEIGHT) < 1e-9:
                upper_bottom.append(f"{number}, S1")
            if part == "LOWER" and abs(zs[k + 2] - PLATE_HEIGHT) < 1e-9:
                lower_top.append(f"{number}, S2")

PRETENSION_NODE = len(nodes) + 1
quarter = math.pi / 4 * (PLATE**2 - HOLE**2) * PLATE_HEIGHT
gravity = load / 4 / quarter  # 밀도 1일 때 부피 힘 (N/mm³)


def numbered(items, per_line=12):
    return "\n".join(", ".join(map(str, items[a:a + per_line])) for a in range(0, len(items), per_line))


def element_lines(elements):
    lines = []
    for element in elements:
        lines.append(", ".join(map(str, element[:11])) + ",")
        lines.append(", ".join(map(str, element[11:])))
    return "\n".join(lines)


on = lambda axis: [n for n, x in nodes.items() if abs(x[axis]) < 1e-9]
edge = lambda side: numbers[(len(rs) - 1, sectors // 2, zs.index(PLATE_HEIGHT), side)]
top, bottom_node = numbers[(0, 0, len(zs) - 1, "")], numbers[(0, 0, 0, "")]
output = "*NODE PRINT, NSET=PRE\nU, RF\n*NODE PRINT, NSET=WATCH\nU\n*CONTACT PRINT, SLAVE=SLAVE, MASTER=MASTER\nCF\n"
with open(path, "w", encoding="ascii") as out:
    out.write("*NODE, NSET=ALL\n")
    for n, x in nodes.items():
        out.write(f"{n}, {x[0]:.10g}, {x[1]:.10g}, {x[2]:.10g}\n")
    out.write(f"*NODE, NSET=PRE\n{PRETENSION_NODE}, 0, 0, 0\n")
    out.write("*ELEMENT, TYPE=C3D20, ELSET=HEX\n" + element_lines(hexes) + "\n")
    out.write("*ELEMENT, TYPE=C3D15, ELSET=WEDGE\n" + element_lines(wedges) + "\n")
    for name, members in sets.items():
        out.write(f"*ELSET, ELSET={name}\n{numbered(members)}\n")
    out.write(f"*NSET, NSET=XSYM\n{numbered(on(0))}\n*NSET, NSET=YSYM\n{numbered(on(1))}\n")
    out.write(f"*NSET, NSET=WATCH\n{edge('LOWER')}, {edge('UPPER')}, {bottom_node}, {top}\n")
    for name, faces in (("CUT", cut), ("SLAVE", upper_bottom), ("MASTER", lower_top)):
        out.write(f"*SURFACE, NAME={name}, TYPE=ELEMENT\n" + "\n".join(faces) + "\n")
    out.write(f"*MATERIAL, NAME=STEEL\n*ELASTIC\n{E}, {NU}\n*DENSITY\n1.0\n")
    if yield_mpa is None:
        for name in ("HEX", "WEDGE"):
            out.write(f"*SOLID SECTION, ELSET={name}, MATERIAL=STEEL\n")
    else:
        out.write(f"*MATERIAL, NAME=SOFT\n*ELASTIC\n{E}, {NU}\n*PLASTIC\n{yield_mpa}, 0.0\n{yield_mpa + hardening_mpa}, 1.0\n*DENSITY\n1.0\n")
        for name, material in (("BOLT", "SOFT"), ("LOWER", "STEEL"), ("UPPER", "STEEL")):
            out.write(f"*SOLID SECTION, ELSET={name}, MATERIAL={material}\n")
    out.write(f"*PRE-TENSION SECTION, SURFACE=CUT, NODE={PRETENSION_NODE}\n0, 0, -1\n")
    out.write("*SURFACE INTERACTION, NAME=TOUCH\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n1e8\n")
    out.write("*CONTACT PAIR, INTERACTION=TOUCH, TYPE=SURFACE TO SURFACE\nSLAVE, MASTER\n")
    out.write(f"*BOUNDARY\nXSYM, 1, 1\nYSYM, 2, 2\n{bottom_node}, 3, 3\n")
    # 힘으로 바로 조이면 처음에 판이 서로 밀지 않아 풀이가 발산한다. 먼저 정한 길이만큼 조인다.
    out.write(f"*STEP\n*STATIC\n*BOUNDARY\n{PRETENSION_NODE}, 1, 1, 0.01\n*END STEP\n")
    static = "*STATIC" if yield_mpa is None else "*STATIC\n0.1, 1.0"
    out.write(f"*STEP, INC=1000\n{static}\n*BOUNDARY, OP=NEW\nXSYM, 1, 1\nYSYM, 2, 2\n{bottom_node}, 3, 3\n")
    out.write(f"*CLOAD\n{PRETENSION_NODE}, 1, {PRELOAD / 4}\n{output}*END STEP\n")
    out.write(f"*STEP, INC=1000\n{static}\n*BOUNDARY, FIXED\n{PRETENSION_NODE}, 1, 1\n*CLOAD, OP=NEW\n")
    out.write(f"*DLOAD\nUPPER, GRAV, {gravity:.12g}, 0, 0, 1\nLOWER, GRAV, {gravity:.12g}, 0, 0, -1\n{output}*END STEP\n")
    if yield_mpa is not None:
        out.write(f"*STEP, INC=1000\n{static}\n*DLOAD, OP=NEW\nUPPER, GRAV, {1e-9 * gravity:.12g}, 0, 0, 1\n{output}*END STEP\n")
print(f"nodes {len(nodes)}, elements {number}, cut faces {len(cut)} at z = {cut_z}")
