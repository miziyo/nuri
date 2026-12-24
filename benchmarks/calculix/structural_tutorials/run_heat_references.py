"""열전도 기본 예제의 CalculiX 기준 값을 만든다. 형상이 모두 상자라서 DC3D8 격자를 직접 쓴다 (gmsh가 필요 없다).

사용: python3 run_heat_references.py > heat_references.toml

예제마다 칸 수 두 가지로 풀어 가는 쪽의 온도 (K)와 두 값의 차이 (`change_K`)를 적는다.
"""
import math
import pathlib
import subprocess
import tempfile

SIGMA = 5.670374419e-8
# C3D8의 면 번호: 자리 (축, 끝)
FACES = {("x", 0): 6, ("x", 1): 4, ("y", 0): 3, ("y", 1): 5}


def solve(size, cells, material, fixed, exchange, points, step="*HEAT TRANSFER, STEADY STATE\n1., 1.\n", amplitude=""):
    """상자 (0,0,0)~size를 cells로 나눠 푼다. fixed: {(축, 끝): (온도, 카드의 덧붙임)}, exchange: {(축, 끝): (카드, 이름, 값)}."""
    conductivity, density, specific_heat, initial = material
    nx, ny, nz = cells
    node = lambda i, j, k: 1 + i + (nx + 1) * (j + (ny + 1) * k)
    on_face = {"x": lambda i, j, end: i == end * nx, "y": lambda i, j, end: j == end * ny}
    grid = [(i, j, k) for k in range(nz + 1) for j in range(ny + 1) for i in range(nx + 1)]
    cell = {(i, j, k): 1 + i + nx * (j + ny * k) for k in range(nz) for j in range(ny) for i in range(nx)}
    text = "*NODE, NSET=NALL\n"
    text += "".join("%d, %.12e, %.12e, %.12e\n" % (node(i, j, k), size[0] * i / nx, size[1] * j / ny, size[2] * k / nz) for i, j, k in grid)
    text += "*ELEMENT, TYPE=DC3D8, ELSET=EALL\n"
    for (i, j, k), number in cell.items():
        corners = [node(i + a, j + b, k + c) for c in (0, 1) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
        text += ", ".join(map(str, [number, *corners])) + "\n"
    text += f"*MATERIAL, NAME=M\n*CONDUCTIVITY\n{conductivity}\n*DENSITY\n{density}\n*SPECIFIC HEAT\n{specific_heat}\n"
    text += f"*SOLID SECTION, ELSET=EALL, MATERIAL=M\n*PHYSICAL CONSTANTS, ABSOLUTE ZERO=0, STEFAN BOLTZMANN={SIGMA}\n"
    text += f"*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, {initial}\n{amplitude}*STEP, INC=100000\n{step}"
    taken = set()
    for (axis, end), (value, extra) in fixed.items():
        chosen = [node(i, j, k) for i, j, k in grid if on_face[axis](i, j, end) and node(i, j, k) not in taken]
        taken.update(chosen)
        text += f"*BOUNDARY{extra}\n" + "".join(f"{number}, 11, 11, {value}\n" for number in chosen)
    for (axis, end), (card, label, values) in exchange.items():
        last = {"x": lambda i, j: i == end * (nx - 1), "y": lambda i, j: j == end * (ny - 1)}[axis]
        text += card + "\n" + "".join(f"{number}, {label}{FACES[axis, end]}, {values}\n" for (i, j, k), number in cell.items() if last(i, j))
    wanted = {name: node(round(p[0] / size[0] * nx), round(p[1] / size[1] * ny), 0) for name, p in points.items()}
    text = text.replace("*STEP,", "*NSET, NSET=SHOWN\n" + ",\n".join(map(str, sorted(set(wanted.values())))) + "\n*STEP,")
    text += "*NODE PRINT, NSET=SHOWN\nNT\n*END STEP\n"
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "job"
        path.with_suffix(".inp").write_text(text)
        result = subprocess.run(["ccx", "-i", "job"], capture_output=True, text=True, cwd=folder)
        if "Job finished" not in result.stdout or "*ERROR" in result.stdout:
            raise RuntimeError(result.stdout[-3000:])
        rows = [row.split() for row in path.with_suffix(".dat").read_text().splitlines()]
    found = {int(row[0]): float(row[1]) for row in rows if len(row) == 2 and row[0].isdigit()}
    return {name: found[number] for name, number in wanted.items()}


def radiating_rod(scale):
    return solve((0.1, 0.01, 0.01), (100 * scale, 2, 1), (55.6, 7850, 460, 1000.0), {("x", 0): (1000.0, "")},
                 {("x", 1): ("*RADIATE", "R", "300., 0.98")}, {"end": (0.1, 0), "middle": (0.05, 0)})


def heat_cube(scale):
    return solve((0.01, 0.01, 0.01), (10 * scale, 2, 1), (96.0, 1, 1, 300.0), {("x", 0): (300.0, ""), ("x", 1): (600.0, "")}, {}, {"middle": (0.005, 0)})


def nafems_t3(scale):
    steps = 640 * scale
    table = "".join("%.6f, %.12f\n" % (32 * n / steps, 100 * math.sin(math.pi * 32 * n / steps / 40)) for n in range(steps + 1))
    degrees = solve((0.1, 0.01, 0.01), (100 * scale, 1, 1), (35.0, 7200, 440.5, 0.0), {("x", 0): (0.0, ""), ("x", 1): (1.0, ", AMPLITUDE=A")}, {},
                    {"inside": (0.08, 0)}, f"*HEAT TRANSFER, DIRECT\n{32 / steps}, 32.\n", f"*AMPLITUDE, NAME=A, TIME=TOTAL TIME\n{table}")
    return {name: value + 273.15 for name, value in degrees.items()}


def nafems_t4(scale):
    air = ("*FILM", "F", "0., 750.")
    degrees = solve((0.6, 1.0, 0.1), (60 * scale, 100 * scale, 1), (52.0, 1, 1, 0.0), {("y", 0): (100.0, "")},
                    {("x", 1): air, ("y", 1): air}, {"side": (0.6, 0.2)})
    return {name: value + 273.15 for name, value in degrees.items()}


if __name__ == "__main__":
    print("# run_heat_references.py가 만든 CalculiX 2.21의 온도 (K). change_K는 칸을 두 배 크게 했을 때 (비정상은 시간 간격도) 바뀐 온도다.")
    for case in (radiating_rod, heat_cube, nafems_t3, nafems_t4):
        coarse, fine = case(1), case(2)
        print(f"\n[{case.__name__}]\nchange_K = {max(abs(fine[name] - coarse[name]) for name in fine):.1e}")
        print("probes = { " + ", ".join(f"{name} = {value:.7g}" for name, value in fine.items()) + " }")
