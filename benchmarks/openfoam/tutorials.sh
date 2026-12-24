#!/usr/bin/env bash
# OpenFOAM 튜토리얼을 그대로 (그리고 칸을 나눠) 풀고 칸 값을 CSV로 쓴다. long_openfoam_tutorials.jl의 기준 자료를 만든다.
# 쓰임: tutorials.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 네 프로세스로 약 6분)
# 준비: Ubuntu 24.04에서 apt-get install openfoam (1912). 튜토리얼은 openfoam-examples 꾸러미를 풀어 쓴다:
#   Docker 이미지는 /usr/share/doc을 설치하지 않으므로 apt-get download openfoam-examples 뒤에 dpkg-deb -x로 푼다.
# 주의: 1912는 function object를 켜면 멈춘다 (IOstream "sha1" 오류). controlDict에서 functions를 뺀다.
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

# prepare <튜토리얼> <새 폴더> <칸을 나누는 수> <끝 시각> <쓰는 간격>
prepare() {
    cp -r "$WORK/examples/$1" "$WORK/$2"
    python3 -I - "$WORK/$2" "$3" "$4" "$5" <<'PYTHON'
import re, sys
case, factor, end, interval = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
path = case + "/system/blockMeshDict"
text = open(path).read()
text = re.sub(r"(hex \([\d ]+\)\s*)\((\d+) (\d+) 1\)", lambda m: f"{m[1]}({int(m[2]) * factor} {int(m[3]) * factor} 1)", text)
open(path, "w").write(text)
path = case + "/system/controlDict"
text = open(path).read()
text = re.sub(r"(?m)^deltaT\s+([\d.e-]+);", lambda m: f"deltaT {float(m[1]) / factor};", text)
settings = {"startFrom": "startTime", "startTime": "0", "endTime": end, "writeInterval": interval,
            "writeFormat": "ascii", "writePrecision": "10", "writeCompression": "off"}
if factor > 1:
    settings.update({"maxCo": "0.5", "maxAlphaCo": "0.5"})
for name, value in settings.items():
    text = re.sub(rf"(?m)^{name}\s.*", f"{name} {value};", text)
if "adjustable" not in text:
    text = re.sub(r"(?m)^writeControl\s.*", "writeControl runTime;", text)
open(path, "w").write(text + "\n#remove (functions)\n")
PYTHON
}

# solve <폴더> <풀이 프로그램>
solve() {
    cd "$WORK/$1"
    blockMesh > log.blockMesh 2>&1
    if [ -f system/setFieldsDict ]; then
        cp 0/alpha.water.orig 0/alpha.water
        setFields > log.setFields 2>&1
    fi
    "$2" > log.solver 2>&1
}

export_case() {
    julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/$1" "$OUTPUT/$2.csv" "${@:3}"
}

CAVITY=incompressible/icoFoam/cavity
BENARD=heatTransfer/buoyantBoussinesqPimpleFoam/BenardCells
DAM=multiphase/interFoam/laminar/damBreak/damBreak
prepare $CAVITY/cavity cavity 1 0.5 0.5
prepare $CAVITY/cavity cavity_x4 4 0.5 0.5
prepare $CAVITY/cavityClipped cavity_clipped 1 0.6 0.6
prepare $CAVITY/cavityClipped cavity_clipped_x4 4 0.6 0.6
prepare $CAVITY/cavityGrade cavity_graded 1 0.7 0.7
prepare $BENARD benard_cells 1 1000 1000
prepare $BENARD benard_cells_x3 3 1000 1000
prepare $DAM dam_break 1 0.4 0.2
prepare $DAM dam_break_x3 3 0.4 0.2
for name in cavity cavity_clipped cavity_graded cavity_x4 cavity_clipped_x4; do (solve $name icoFoam); done
(solve benard_cells buoyantBoussinesqPimpleFoam) &
(solve benard_cells_x3 buoyantBoussinesqPimpleFoam) &
(solve dam_break interFoam) &
(solve dam_break_x3 interFoam) &
for job in $(jobs -p); do wait "$job"; done

for name in cavity cavity_x4; do export_case $name $name 0.5 U; done
for name in cavity_clipped cavity_clipped_x4; do export_case $name $name 0.6 U; done
export_case cavity_graded cavity_graded 0.7 U
for name in benard_cells benard_cells_x3; do export_case $name $name 1000 U T; done
for name in dam_break dam_break_x3; do
    for time in 0.2 0.4; do export_case $name ${name}_$time $time alpha.water; done
done
