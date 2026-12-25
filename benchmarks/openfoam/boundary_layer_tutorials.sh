#!/usr/bin/env bash
# 벽까지 푸는 OpenFOAM 튜토리얼 두 개를 튜토리얼의 난류 모형 (kOmegaSST) 그대로 풀어 long_openfoam_turbulent.jl의 기준 자료를 만든다.
# 쓰임: boundary_layer_tutorials.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 약 20분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# - backward_step: simpleFoam/backwardFacingStep2D. 계단 앞 5 H에서 뒤 20 H까지의 칸을 셋마다 하나씩 남긴다.
# - flat_plate_friction: simpleFoam/turbulentFlatPlate. 튜토리얼에 적힌 격자 가운데 3단계 (137 x 97칸, 벽 옆 칸의 y+가 1쯤)를 쓴다.
# - flat_plate_friction_x2: 같은 문제를 방향마다 칸을 2배로 나눠 12,000번 되풀이한 것. 튜토리얼의 격자는 마찰을 2.5 % 작게 낸다.
#   앞 끝에서 0.97 m의 값은 튜토리얼 격자 0.00256, 이 격자 0.00262, NASA의 같은 모형 0.00268이다 (Turbulence Modeling Resource, 2D zero pressure gradient flat plate, CFL3D).
#   마찰은 벽 옆 칸의 속도로 구한다: ν U/d. 튜토리얼의 function object는 이 꾸러미에서 멈춘다.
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
cp -r "$WORK/examples/incompressible/simpleFoam/backwardFacingStep2D" "$WORK/step"
cp -r "$WORK/examples/incompressible/simpleFoam/turbulentFlatPlate" "$WORK/plate"
cp -r "$WORK/plate/0.kOmegaSST" "$WORK/plate/0"
cp "$WORK/plate/constant/turbulenceProperties-kOmegaSST" "$WORK/plate/constant/turbulenceProperties"
cp -r "$WORK/plate" "$WORK/plate_x2"
sed -i 's/^endTime .*/endTime 12000;/; s/^writeInterval .*/writeInterval 4000;/' "$WORK/plate_x2/system/controlDict"
python3 -I - "$WORK" <<'PYTHON'
import re, sys
for name, times in (("plate", 1), ("plate_x2", 2)):
    path = f"{sys.argv[1]}/{name}/system/blockMeshDict"
    text = open(path).read()
    blocks = f"""blocks
(
    hex (6 7 10 11 0 1 4 5) ({24 * times} {97 * times} 1) simpleGrading (((1 9 0.15)(0.1 3 0.9)) 9300 1)
    hex (7 8 9 10 1 2 3 4) ({113 * times} {97 * times} 1) simpleGrading (((0.1 22 1.5)(0.35 23 7)(0.515 12 1)) 9300 1)
);
"""
    text, count = re.subn(r"(?s)\nblocks\s*\(.*?\n\);\n", lambda match: "\n" + blocks, text)
    if count != 1:
        sys.exit("blockMeshDict: the blocks were not found")
    open(path, "w").write(text)
PYTHON

solve() {
    cd "$WORK/$1"
    printf '\n#remove (functions)\n' >> system/controlDict
    blockMesh > log.blockMesh 2>&1
    simpleFoam > log.solver 2>&1
}
(solve step) &
(solve plate) &
(solve plate_x2) &
for job in $(jobs -p); do wait "$job"; done

last_time() { find "$WORK/$1" -maxdepth 1 -name '[1-9]*' -printf '%f\n' | sort -g | tail -n 1; }
for name in step plate plate_x2; do
    julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/$name" "$WORK/$name.csv" "$(last_time $name)" U
done
python3 -I - "$WORK" "$OUTPUT" <<'PYTHON'
import csv, sys
work, output = sys.argv[1:]
HEIGHT, SPEED, VISCOSITY = 0.0127, 69.4, 1.388e-5

def rows(name):
    with open(f"{work}/{name}.csv") as file:
        return [{key.replace(".", "_"): float(value) for key, value in row.items()} for row in csv.DictReader(file)]

step = [cell for cell in rows("step") if -5 * HEIGHT < cell["x"] < 20 * HEIGHT][::3]
with open(f"{output}/backward_step.csv", "w") as file:
    file.write("x,y,U_x,U_y\n")
    file.writelines(",".join(f"{cell[key]:.5g}" for key in ("x", "y", "U_x", "U_y")) + "\n" for cell in step)

for name, output_name in (("plate", "flat_plate_friction"), ("plate_x2", "flat_plate_friction_x2")):
    plate = rows(name)
    lowest = min(cell["y"] for cell in plate)
    wall = sorted((cell for cell in plate if cell["x"] > 0 and cell["y"] < 1.01 * lowest), key=lambda cell: cell["x"])
    with open(f"{output}/{output_name}.csv", "w") as file:
        file.write("x,friction\n")
        file.writelines(f"{cell['x']:.6g},{VISCOSITY * cell['U_x'] / cell['y'] / (SPEED**2 / 2):.6g}\n" for cell in wall)
PYTHON
