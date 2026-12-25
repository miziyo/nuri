#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam/circuitBoardCooling을 벽까지 가는 칸 (24,384칸, kOmegaSST)으로 풀어 long_openfoam_buoyant.jl의 기준 자료를 만든다.
# 쓰임: circuit_board.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 10분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼은 벽 법칙만 쓰는 굵은 칸 (12.5~20 mm)이라 자연 대류의 얇은 층을 풀지 못한다 (보고서 137j).
# 처음에는 튜토리얼의 완화로 풀고, 흐름이 잡히면 완화를 풀어 온도가 끝까지 변하게 한다. 튜토리얼의 멈추는 조건은 온도가 정해지기 전에 멈추므로 뺀다.
# - circuit_board_rises: 기판마다 두 면의 평균 온도 상승 (K)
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
SOURCE="$WORK/package/tree/usr/share/doc/openfoam-examples/examples/heatTransfer/buoyantSimpleFoam/circuitBoardCooling"
CASE="$WORK/case"
mkdir -p "$CASE/0" "$CASE/system" "$CASE/constant"
cp "$SOURCE"/system/{controlDict,fvSchemes,fvSolution}* "$CASE/system/"
cp "$SOURCE"/constant/{g,thermophysicalProperties,turbulenceProperties}* "$CASE/constant/"
find "$CASE" -name '*.gz' -exec gunzip -q {} +
python3 -I "$TOOLS/circuit_board_case.py" make "$CASE"
sed -i 's/kEpsilon/kOmegaSST/' "$CASE/constant/turbulenceProperties"
echo 'wallDist { method meshWave; }' >> "$CASE/system/fvSchemes"
sed -i '/^libs/d; s/^startFrom .*/startFrom latestTime;/; s/^endTime .*/endTime 3000;/; s/^writeInterval .*/writeInterval 3000;/' "$CASE/system/controlDict"
sed -i '/residualControl/,/^    }/d' "$CASE/system/fvSolution"
cd "$CASE"
blockMesh > mesh.log
buoyantSimpleFoam > start.log
sed -i 's/momentumPredictor no;/momentumPredictor yes; consistent yes;/; s/^    U .*/    U 0.7;/; s/^    h .*/    h 0.95;/; s/"(k|epsilon|omega)" 0.3;/"(k|epsilon|omega)" 0.6;/' system/fvSolution
sed -i 's/^endTime .*/endTime 12000;/' system/controlDict
buoyantSimpleFoam > solve.log
python3 -I "$TOOLS/circuit_board_case.py" read "$CASE/12000/T" "$OUTPUT/circuit_board_rises.csv"
