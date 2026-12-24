#!/usr/bin/env bash
# OpenFOAM 튜토리얼 interFoam/RAS/floatingObject를 풀고 몸의 자리와 기울기를 CSV로 쓴다. long_openfoam_tutorials.jl의 기준 자료다.
# 쓰임: floating_object.sh <비어 있는 작업 폴더> <conda 환경 폴더> <CSV 폴더>    (가는 격자는 한 프로세스로 약 30분)
# Ubuntu의 OpenFOAM 1912는 이 문제에서 약 0.3초에 발산한다. 그래서 conda-forge의 2412를 쓴다:
#   micromamba create -p <환경 폴더> -c conda-forge openfoam=2412
# 주의: 이 꾸러미는 점성력이 약 34 % 크다. 여기서는 압력이 몸을 움직이므로 영향이 작다.
# 튜토리얼에서 바꾼 것: 몸을 4초까지 붙잡아 두는 표를 빼고 처음부터 놓는다. "laminar"는 난류 모형을 끈 풀이, "_x2"는 칸을 2배로 나눈 풀이다.
set -euo pipefail
WORK=$(realpath -m "$1")
ENVIRONMENT=$(realpath "$2")
OUTPUT=$(realpath "$3")
TOOLS=$(cd "$(dirname "$0")" && pwd)
TUTORIAL=$(find "$ENVIRONMENT" -type d -path '*interFoam/RAS/floatingObject' | head -n 1)
mkdir -p "$WORK"
export WM_PROJECT_DIR=$ENVIRONMENT LD_LIBRARY_PATH=$ENVIRONMENT/lib FOAM_ETC=$ENVIRONMENT/etc WM_PROJECT_ETC=$ENVIRONMENT/etc

# solve_floating <새 폴더> <난류 모형> <칸을 나누는 수> <끝 시각>
solve_floating() {
    cp -r "$TUTORIAL" "$WORK/$1"
    cd "$WORK/$1"
    cp -r 0.orig 0
    python3 -I - "$2" "$3" "$4" <<'PYTHON'
import re, sys
model, factor, end = sys.argv[1], int(sys.argv[2]), sys.argv[3]
def change(path, edit):
    text = open(path).read()
    changed = edit(text)
    assert changed != text, path
    open(path, "w").write(changed)
change("constant/dynamicMeshDict", lambda text: re.sub(r"accelerationRelaxation table\s*\(.*?\n\s*\);", "accelerationRelaxation 0.7;", text, flags=re.S))
if model != "RAS":
    change("constant/turbulenceProperties", lambda text: re.sub(r"simulationType\s+RAS;", f"simulationType {model};", text))
if factor > 1:
    change("system/blockMeshDict", lambda text: text.replace("(20 20 30)", f"({20 * factor} {20 * factor} {30 * factor})"))
def control(text):
    settings = {"endTime": end, "writeInterval": end}
    if factor > 1:
        settings.update({"maxCo": "0.5", "maxAlphaCo": "0.5"})
    for name, value in settings.items():
        text = re.sub(rf"(?m)^{name}\s.*", f"{name} {value};", text)
    return text + "\n#remove (functions)\n"
change("system/controlDict", control)
PYTHON
    PATH=$ENVIRONMENT/bin:$PATH bash -c 'blockMesh && topoSet && subsetMesh -overwrite c0 -patch floatingObject && setFields' > log.prepare 2>&1
    "$ENVIRONMENT/bin/interFoam" > log.solver 2>&1
    python3 -I "$TOOLS/export_floating.py" log.solver "$OUTPUT/$1.csv" 0.05
}

(solve_floating floating_object_kepsilon RAS 1 2.5) &
(solve_floating floating_object_laminar laminar 1 2.5) &
(solve_floating floating_object_laminar_x2 laminar 2 2.5) &
for job in $(jobs -p); do wait "$job"; done
