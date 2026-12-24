"""면끼리 주고받는 복사 예제의 CalculiX 기준 값을 만든다. 형상이 모두 상자로 되어 있어 DC3D8 격자를 직접 쓴다.

사용: python3 run_cavity_references.py > cavity_references.toml

1. cavity_radiation_plates: FreeCAD ccx_cavity_radiation. 8 mm 떨어진 강판 두 장.
2. furnace, furnace_steady: CalculiX 설명서 5.4의 가열로를 껍데기 대신 두께 10 mm의 덩어리 요소로 만든 것.
   위쪽 바깥의 움직이는 공기는 300 K인 멈춘 공기로 바꿨다.

칸 수 두 가지로 풀어 촘촘한 쪽의 온도 (K)와 두 값의 차이 (`change_K`)를 적는다. `time_s`는 푸는 데 걸린 시간이다.
"""
import itertools
import pathlib
import subprocess
import tempfile
import time

SIGMA = 5.670374419e-8
# C3D8의 면 번호: (축, 요소의 어느 쪽)
FACES = {(0, 0): 6, (0, 1): 4, (1, 0): 3, (1, 1): 5, (2, 0): 1, (2, 1): 2}


def solve(lines, is_solid, material, fixed, exchange, points, step, amplitude=""):
    """축마다의 격자선 `lines`로 나눈 칸 가운데 `is_solid(가운데 점)`인 칸을 푼다.

    fixed(점) -> 온도 또는 None. exchange(면의 가운데, 축, 쪽) -> [(카드, 이름의 앞, 이름의 뒤, 값)].
    """
    conductivity, density, specific_heat, initial = material
    counts = [len(line) for line in lines]
    number = lambda index: 1 + index[0] + counts[0] * (index[1] + counts[1] * index[2])
    middle = lambda cell: tuple((lines[a][cell[a]] + lines[a][cell[a] + 1]) / 2 for a in range(3))
    cells = [cell for cell in itertools.product(*(range(count - 1) for count in counts)) if is_solid(middle(cell))]
    solid = set(cells)
    corners = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
    elements, used, cards = [], {}, {}
    for position, cell in enumerate(cells, 1):
        nodes = [tuple(cell[a] + corner[a] for a in range(3)) for corner in corners]
        used.update((number(node), tuple(lines[a][node[a]] for a in range(3))) for node in nodes)
        elements.append(", ".join(map(str, [position, *map(number, nodes)])))
        for axis, side in FACES:
            neighbor = tuple(cell[a] + (2 * side - 1) * (a == axis) for a in range(3))
            if neighbor in solid:
                continue
            place = tuple(lines[a][cell[a] + side] if a == axis else middle(cell)[a] for a in range(3))
            for card, before, after, values in exchange(place, axis, side):
                cards.setdefault(card, []).append(f"{position}, {before}{FACES[axis, side]}{after}, {values}")
    text = "*NODE, NSET=NALL\n" + "".join("%d, %.12e, %.12e, %.12e\n" % (key, *place) for key, place in used.items())
    text += "*ELEMENT, TYPE=DC3D8, ELSET=EALL\n" + "\n".join(elements) + "\n"
    text += f"*MATERIAL, NAME=M\n*CONDUCTIVITY\n{conductivity}\n*DENSITY\n{density}\n*SPECIFIC HEAT\n{specific_heat}\n"
    text += f"*SOLID SECTION, ELSET=EALL, MATERIAL=M\n*PHYSICAL CONSTANTS, ABSOLUTE ZERO=0, STEFAN BOLTZMANN={SIGMA}\n"
    text += f"*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, {initial}\n{amplitude}"
    wanted = {name: min(used, key=lambda key: sum((a - b) ** 2 for a, b in zip(used[key], place))) for name, place in points.items()}
    text += "*NSET, NSET=SHOWN\n" + ",\n".join(map(str, sorted(set(wanted.values())))) + f"\n*STEP, INC=100000\n{step}"
    held = "".join(f"{key}, 11, 11, {fixed(place)}\n" for key, place in used.items() if fixed(place) is not None)
    text += f"*BOUNDARY{', AMPLITUDE=A' if amplitude else ''}\n{held}"
    text += "".join(card + "\n" + "\n".join(rows) + "\n" for card, rows in cards.items())
    text += "*NODE PRINT, NSET=SHOWN, FREQUENCY=100000\nNT\n*END STEP\n"
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "job"
        path.with_suffix(".inp").write_text(text)
        start = time.time()
        result = subprocess.run(["ccx", "-i", "job"], capture_output=True, text=True, cwd=folder)
        time_s = time.time() - start
        if "Job finished" not in result.stdout or "*ERROR" in result.stdout:
            raise RuntimeError(result.stdout[-3000:])
        rows = [row.split() for row in path.with_suffix(".dat").read_text().splitlines()]
    found = {int(row[0]): float(row[1]) for row in rows if len(row) == 2 and row[0].isdigit()}
    return {name: found[key] for name, key in wanted.items()}, time_s


def near(a, b):
    return abs(a - b) < 1e-9


def evenly(low, high, count):
    return [low + (high - low) * n / count for n in range(count + 1)]


STEADY = "*HEAT TRANSFER, STEADY STATE\n1., 1.\n"


def plates(scale):
    lines = (evenly(0, 0.1, 25 * scale), evenly(-0.024, -0.004, 5 * scale) + evenly(0.004, 0.024, 5 * scale), [0.0, 0.001])
    # 음수인 주위 온도는 닫힌 공동이라는 뜻이다 (보는 비율의 합을 1로 맞춘다).
    exchange = lambda place, axis, side: [("*RADIATE", "R", "CR", "-300., 0.02")] if axis == 1 and near(abs(place[1]), 0.004) else []
    fixed = lambda place: 373.0 if near(place[1], 0.024) else 293.0 if near(place[1], -0.024) else None
    return solve(lines, lambda place: abs(place[1]) > 0.004, (43.0, 7900, 590, 300.0), fixed, exchange,
                 {"lower": (0.05, -0.004, 0), "upper": (0.05, 0.004, 0)}, STEADY)


def furnace(scale, step=STEADY, amplitude=""):
    line = evenly(-0.01, 0, scale)[:-1] + evenly(0, 0.3, 10 * scale) + evenly(0.3, 0.31, scale)[1:]
    inside = lambda place: all(-1e-9 < value < 0.3 + 1e-9 for value in place)

    def exchange(place, axis, side):
        if inside(place):
            return [("*RADIATE", "R", "CR", f"-300., {0.8 if near(place[2], 0.3) else 1.0}")]
        if near(place[2], 0.31):
            return [("*RADIATE", "R", "", "300., 0.8"), ("*FILM", "F", "", "300., 25.")]
        return []

    fixed = lambda place: 1000.0 if near(place[2], -0.01) else None
    return solve((line, line, line), lambda place: not inside(place), (50.0, 7800, 446, 300.0), fixed, exchange,
                 {"bottom": (0.15, 0.15, 0), "side": (0.31, 0.15, 0.15), "top": (0.15, 0.15, 0.31), "top_corner": (0.31, 0.31, 0.31)}, step, amplitude)


def furnace_heating(scale):
    """바닥을 1 s 동안 300 K에서 1000 K로 올리고 200 s까지 둔다. 보는 비율의 행렬이 꽉 차 있어 오래 걸리므로 시간 간격만 줄인다."""
    step = f"*HEAT TRANSFER, DIRECT\n{2.0 / scale}, 200.\n"
    return furnace(1, step, "*AMPLITUDE, NAME=A, TIME=TOTAL TIME\n0, 0.3, 1, 1, 1000, 1\n")


if __name__ == "__main__":
    print("# run_cavity_references.py가 만든 CalculiX 2.21의 온도 (K). change_K는 칸을 두 배 크게 했을 때 (furnace_heating은 시간 간격을 두 배로 했을 때) 바뀐 온도다.")
    for name, case in (("cavity_radiation_plates", plates), ("furnace_steady", furnace), ("furnace_heating", furnace_heating)):
        (coarse, _), (fine, time_s) = case(1), case(2)
        print(f"\n[{name}]\nchange_K = {max(abs(fine[key] - coarse[key]) for key in fine):.1e}\ntime_s = {time_s:.1f}")
        print("probes = { " + ", ".join(f"{key} = {value:.7g}" for key, value in fine.items()) + " }", flush=True)
