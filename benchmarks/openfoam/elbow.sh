#!/usr/bin/env bash
# OpenFOAM 튜토리얼 icoFoam/elbow를 튜토리얼의 격자와 그것을 방향마다 8배로 나눈 격자로 풀어 long_openfoam_turbulent.jl의 기준 자료를 만든다.
# 쓰임: elbow.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 약 20분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미, python3-numpy. 자세한 것은 tutorials.sh에 적었다.
# - elbow_x8: 58,752칸. 칸을 일곱마다 하나씩 남긴다. 튜토리얼의 918칸은 이 풀이와 속도가 22 % 다르다.
set -euo pipefail
WORK=$(realpath -m "$1")
OUTPUT=$(realpath -m "$2")
TOOLS=$(cd "$(dirname "$0")" && pwd)
LEVELS=3
export WM_PROJECT_DIR=/usr/share/openfoam
mkdir -p "$WORK" "$OUTPUT"
if [ -n "$(ls -A "$WORK")" ]; then
    echo "the work folder $WORK is not empty; give a new one" >&2
    exit 1
fi
mkdir "$WORK/package"
(cd "$WORK/package" && apt-get download openfoam-examples && dpkg-deb -x ./*.deb tree)
cp -r "$WORK/package/tree/usr/share/doc/openfoam-examples/examples/incompressible/icoFoam/elbow" "$WORK/coarse"
find "$WORK/coarse" -name '*.gz' -exec gunzip -q {} +
cd "$WORK/coarse"
fluentMeshToFoam elbow.msh > log.mesh 2>&1
mkdir -p "$WORK/fine/constant"
cp -r 0 system "$WORK/fine/"
cp constant/transportProperties "$WORK/fine/constant/"
python3 -I "$TOOLS/elbow_mesh.py" constant/polyMesh "$LEVELS" "$WORK/fine/fine.msh"
cd "$WORK/fine"
gmshToFoam fine.msh > log.mesh 2>&1
python3 -I - constant/polyMesh/boundary <<'PYTHON'
import re, sys

def set_type(patch):
    name = patch.group(1)
    kind = "wall" if name.startswith("wall") else "empty" if name.startswith("front") else "patch"
    return patch.group(0).replace("patch;", kind + ";", 1)

text = re.sub(r"([\w-]+)\s*\{[^}]*\}", set_type, open(sys.argv[1]).read())
open(sys.argv[1], "w").write(re.sub(r"physicalType[^;]*;", "", text))
PYTHON
sed -i 's/^deltaT .*/deltaT 0.00625;/; s/^writeControl.*/writeControl runTime;/; s/^writeInterval.*/writeInterval 10;/' system/controlDict
icoFoam > log.solver 2>&1
EVERY=7 julia --startup-file=no "$TOOLS/export_cells.jl" . "$WORK/all.csv" 10 U
cut -d, -f1,2,4,5 "$WORK/all.csv" > "$OUTPUT/elbow_x8.csv"
