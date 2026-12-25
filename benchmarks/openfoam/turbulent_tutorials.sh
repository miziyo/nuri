#!/usr/bin/env bash
# 난류가 필요한 OpenFOAM 튜토리얼을 realizableKE와 가는 칸으로 풀어 long_openfoam_turbulent.jl의 기준 자료를 만든다.
# 쓰임: turbulent_tutorials.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 네 프로세스로 약 2시간)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# - pitz_daily_uniform: simpleFoam/pitzDaily. 튜토리얼의 늘어나는 칸을 나누면 해가 하나로 정해지지 않아, 고른 칸 0.635 mm로 바꿨다.
# - turbulent_cavity: pisoFoam/RAS/cavity, 칸 40 x 40, 30초.
# - pitz_daily_start: pimpleFoam/RAS/pitzDaily, 같은 고른 칸, 시간 단계는 Courant 수 0.5까지. 0.03, 0.06, 0.3초의 속도와 0.1~0.3초의 평균 속도.
# - TJunction: pimpleFoam/RAS/TJunction, 칸 1 mm, 유입 전압력은 처음부터 40 m²/s². 0.4초의 관마다의 평균 속도를 화면에 적는다 (벤치마크의 JUNCTION_SPEEDS).
#   튜토리얼의 처음 ε (200)은 난류를 1 ms 만에 없앤다. realizableKE로 칸 1~2 mm를 쓰면 난류가 다시 살아나지 않아 관 마찰이 식의 절반까지 준다.
#   그래서 다 발달한 관에 가까운 값 (k 0.3, ε 19)에서 시작한다.
set -euo pipefail
WORK=$(realpath -m "$1")
OUTPUT=$(realpath -m "$2")
TOOLS=$(cd "$(dirname "$0")" && pwd)
export WM_PROJECT_DIR=/usr/share/openfoam
mkdir -p "$WORK" "$OUTPUT"
if [ -n "$(ls -A "$WORK")" ]; then
    echo "the work folder $WORK is not empty; give a new one" >&2
    exit 1
fi
mkdir "$WORK/package"
(cd "$WORK/package" && apt-get download openfoam-examples && dpkg-deb -x ./*.deb tree)
mv "$WORK/package/tree/usr/share/doc/openfoam-examples/examples" "$WORK/examples"
find "$WORK/examples" -name '*.gz' -not -path '*/resources/*' -exec gunzip -q {} +

# prepare <튜토리얼> <새 폴더> <종류> <끝 시각> <쓰는 간격> <시간 단계>
prepare() {
    cp -r "$WORK/examples/incompressible/$1" "$WORK/$2"
    python3 -I - "$WORK/$2" "$3" "$4" "$5" "$6" <<'PYTHON'
import re, sys
case, kind, end, interval, step = sys.argv[1:]

def change(name, *pairs):
    path = f"{case}/{name}"
    text = open(path).read()
    for pattern, new in pairs:
        text, count = re.subn(pattern, new, text)
        if count == 0:
            sys.exit(f"{path}: nothing matches {pattern}")
    open(path, "w").write(text)

change("constant/turbulenceProperties", (r"(RASModel\s+)\w+;", r"\1realizableKE;"))
change("system/controlDict", (r"(?m)^startFrom\s.*", "startFrom latestTime;"), (r"(?m)^endTime\s.*", f"endTime {end};"),
       (r"(?m)^writeInterval\s.*", f"writeInterval {interval};"), (r"(?m)^deltaT\s.*", f"deltaT {step};"),
       (r"(?m)^writePrecision\s.*", "writePrecision 8;"), (r"(?m)^writeFormat\s.*", "writeFormat ascii;"))
open(f"{case}/system/controlDict", "a").write("\n#remove (functions)\n")
schemes = open(f"{case}/system/fvSchemes").read()
if "wallDist" not in schemes:
    open(f"{case}/system/fvSchemes", "a").write("\nwallDist { method meshWave; }\n")
if kind in ("pitz", "start"):
    counts = {"0 3 4 1": (32, 40), "2 5 6 3": (324, 40), "3 6 7 4": (324, 40), "5 8 9 6": (132, 40), "6 9 10 7": (132, 40)}
    lines = "\n".join(f"    hex ({low} {' '.join(str(int(v) + 11) for v in low.split())}) ({x} {y} 1) simpleGrading (1 1 1)" for low, (x, y) in counts.items())
    change("system/blockMeshDict", (r"(?s)\nblocks\s*\(.*?\n\);", "\nblocks\n(\n" + lines + "\n);"))
if kind == "start":
    change("system/controlDict", (r"(?m)^writeControl\s.*", "writeControl adjustableRunTime;"), (r"(?m)^adjustTimeStep\s.*", "adjustTimeStep yes;"),
           (r"(?m)^maxCo\s.*", "maxCo 0.5;"))
if kind == "pitz":
    change("system/fvSolution", (r"(residualControl\s*\{)[^}]*\}", r'\1 p 1e-5; U 1e-6; "(k|epsilon|omega|f|v2)" 1e-6; }'))
if kind in ("cavity", "junction"):
    factor = {"cavity": 2, "junction": 4}[kind]
    depth = 1 if kind == "cavity" else factor
    change("system/blockMeshDict", (r"\) \((\d+) (\d+) (\d+)\) simple",
                                    lambda m: f") ({int(m[1]) * factor} {int(m[2]) * factor} {int(m[3]) * depth}) simple"))
if kind == "junction":
    change("0/p", (r"\(0\s+10\)", "(0 40)"))
    change("0/k", (r"(internalField\s+uniform)\s.*", r"\1 0.3;"))
    change("0/epsilon", (r"(internalField\s+uniform)\s.*", r"\1 19;"))
PYTHON
}

solve() {
    cd "$WORK/$1"
    blockMesh > log.blockMesh 2>&1
    "$2" > log.solver 2>&1
}

prepare simpleFoam/pitzDaily pitz pitz 3000 500 1
prepare pisoFoam/RAS/cavity cavity cavity 30 10 0.0025
prepare pimpleFoam/RAS/TJunction junction junction 0.4 0.1 0.0001
prepare pimpleFoam/RAS/pitzDaily start start 0.3 0.01 0.00001
(solve pitz simpleFoam) &
(solve start pimpleFoam) &
(solve cavity pisoFoam) &
(solve junction pimpleFoam) &
for job in $(jobs -p); do wait "$job"; done

last_time() { find "$WORK/$1" -maxdepth 1 -name '[1-9]*' -printf '%f\n' | sort -g | tail -n 1; }
julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/pitz" "$WORK/pitz.csv" "$(last_time pitz)" U p
START_TIMES=$(find "$WORK/start" -maxdepth 1 -name '0.*' -printf '%f\n' | sort -g)
for time in $START_TIMES; do
    julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/start" "$WORK/start_$time.csv" "$time" U
done
julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/cavity" "$WORK/cavity.csv" 30 U
julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/junction" "$WORK/junction.csv" 0.4 U

# 파일을 줄이려고 pitzDaily는 일곱 칸마다 하나와, 다시 붙는 자리를 재는 바닥 위 3.5 mm만 남긴다.
python3 -I - "$WORK" "$OUTPUT" <<'PYTHON'
import csv, sys
work, output = sys.argv[1:]

def rows(path):
    with open(path) as file:
        return [{name.replace(".", "_"): float(value) for name, value in row.items()} for row in csv.DictReader(file)]

def write(name, cells, columns):
    with open(f"{output}/{name}.csv", "w") as file:
        file.write(",".join(columns) + "\n")
        file.writelines(",".join(f"{cell[column]:.5g}" for column in columns) + "\n" for cell in cells)

pitz = [cell for number, cell in enumerate(rows(f"{work}/pitz.csv"))
        if number % 7 == 0 or (0 < cell["x"] < 0.206 and cell["y"] + 0.0254 < 0.0035)]
write("pitz_daily_uniform", pitz, ["x", "y", "U_x", "U_y", "p"])
starts = {round(n * 0.01, 2): rows(f"{work}/start_{n * 0.01:g}.csv") for n in [3, 6, *range(10, 31)]}
settling = [cells for time, cells in starts.items() if time >= 0.1]
columns = ["x", "y"] + [f"{name}_{axis}" for name in ("early", "middle", "last", "mean") for axis in "xy"]
chosen = []
for number in range(0, len(starts[0.3]), 10):
    cell = {"x": starts[0.3][number]["x"], "y": starts[0.3][number]["y"]}
    for name, time in (("early", 0.03), ("middle", 0.06), ("last", 0.3)):
        cell |= {f"{name}_x": starts[time][number]["U_x"], f"{name}_y": starts[time][number]["U_y"]}
    cell |= {f"mean_{axis}": sum(cells[number][f"U_{axis}"] for cells in settling) / len(settling) for axis in "xy"}
    chosen.append(cell)
write("pitz_daily_start", chosen, columns)
write("turbulent_cavity", rows(f"{work}/cavity.csv"), ["x", "y", "U_x", "U_y"])

def section_speed(cells, axis, place):
    if axis == "y":
        cells = [cell for cell in cells if 0.2 < cell["x"] < 0.22]
    nearest = min((cell[axis] for cell in cells), key=lambda value: abs(value - place))
    speeds = [cell["U_" + axis] for cell in cells if abs(cell[axis] - nearest) < 1e-6]
    return abs(sum(speeds) / len(speeds))

junction = rows(f"{work}/junction.csv")
for name, axis, place in (("inlet", "x", 0.1), ("outlet1", "y", -0.15), ("outlet2", "y", 0.15)):
    print(name, section_speed(junction, axis, place))
PYTHON
