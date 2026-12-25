#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam/buoyantCavity를 튜토리얼 그대로 (kOmegaSST, 35 x 150 x 15칸) 풀어 long_openfoam_buoyant.jl의 기준 자료를 만든다.
# 쓰임: buoyant_cavity.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 25분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼의 1,000번 되풀이에서는 두 벽의 열이 2배 가까이 다르다. 두 벽의 열이 1 % 안에서 같아지게 9,000번 되풀이한다.
# - buoyant_cavity: 가운데 단면 (z = 0)의 칸. 높이 방향으로 세 줄에 한 줄을 남긴다.
# - buoyant_cavity_heat: 가운데 단면에서 두 벽의 누셀 수 (폭 76 mm, 온도 차이 19.6 K). 벽 옆 칸의 온도로 구한다.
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
cp -r "$WORK/package/tree/usr/share/doc/openfoam-examples/examples/heatTransfer/buoyantSimpleFoam/buoyantCavity" "$WORK/case"
find "$WORK/case" -name '*.gz' -not -path '*/validation/*' -exec gunzip -q {} +
sed -i 's/^endTime .*/endTime 9000;/; s/^writeInterval .*/writeInterval 1000;/' "$WORK/case/system/controlDict"
(cd "$WORK/case" && blockMesh > mesh.log && buoyantSimpleFoam > solve.log)
julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/case" "$WORK/cells.csv" 9000 U T
python3 -I - "$WORK/cells.csv" "$OUTPUT" <<'PYTHON'
import csv, sys

path, output = sys.argv[1:]
WIDTH, HOT, COLD = 0.076, 307.75, 288.15
with open(path) as file:
    cells = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(file)]
middle = [cell for cell in cells if abs(cell["z"]) < 1e-3]
heights = sorted({cell["y"] for cell in middle})
kept = set(heights[1::3])
with open(f"{output}/buoyant_cavity.csv", "w") as file:
    file.write("x,y,U_y,T\n")
    file.writelines(f"{cell['x']:.5g},{cell['y']:.5g},{cell['U_y']:.4g},{cell['T']:.6g}\n" for cell in middle if cell["y"] in kept)
gap = min(cell["x"] for cell in middle)
cold = [(cell["T"] - COLD) / gap for cell in middle if cell["x"] < 1.01 * gap]
hot = [(HOT - cell["T"]) / gap for cell in middle if cell["x"] > WIDTH - 1.01 * gap]
with open(f"{output}/buoyant_cavity_heat.csv", "w") as file:
    file.write("hot,cold\n" + ",".join(f"{sum(wall) / len(wall) * WIDTH / (HOT - COLD):.5g}" for wall in (hot, cold)) + "\n")
PYTHON
