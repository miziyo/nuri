#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam의 hotRadiationRoom을 풀어 long_openfoam_radiation.jl의 기준 자료를 만든다.
# 쓰임: radiation_room.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 20분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼의 멈추는 조건 (잔차 1e-3)에서는 공기가 아직 데워지는 중이다 (935번. 공기가 받는 열 5.7 kW 가운데 4.8 kW가 남는다).
# 그래서 엔탈피의 완화를 0.2에서 0.7로 바꾸고, 멈추는 조건 없이 3,000번 되풀이한다. 나머지는 튜토리얼 그대로다.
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
TUTORIAL="$WORK/package/tree/usr/share/doc/openfoam-examples/examples/heatTransfer/buoyantSimpleFoam/hotRadiationRoom"
find "$TUTORIAL" -name '*.gz' -exec gunzip -q {} +
mkdir "$WORK/room"
cp -r "$TUTORIAL"/{0,constant,system} "$WORK/room/"

python3 -I - "$WORK/room/system" <<'PYTHON'
import re, sys

folder = sys.argv[1]
solution = open(f"{folder}/fvSolution").read()
solution = re.sub(r"residualControl\s*\{.*?\}", "", solution, flags=re.S)
solution, count = re.subn(r"(\n\s*h\s+)0\.2;", r"\g<1>0.7;", solution)
assert count == 1
open(f"{folder}/fvSolution", "w").write(solution)
control = open(f"{folder}/controlDict").read()
control = re.sub(r"endTime\s+\d+;", "endTime 3000;", control)
control = re.sub(r"writeInterval\s+\d+;", "writeInterval 3000;", control)
control = re.sub(r"writeFormat\s+\w+;", "writeFormat ascii;", control)
open(f"{folder}/controlDict", "w").write(control)
PYTHON
(cd "$WORK/room" && blockMesh > mesh.log && buoyantSimpleFoam > solve.log)

python3 -I "$TOOLS/radiation_room_read.py" "$WORK/room" 3000 "$OUTPUT/radiation_room"
