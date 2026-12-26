#!/usr/bin/env bash
# radiation_room_fine.sh가 푼 hotRadiationRoom을 난류 에너지가 정해질 때까지 이어 풀어 long_openfoam_radiation.jl의 기준 자료를 만든다.
# 쓰임: radiation_room_settled.sh <radiation_room_fine.sh의 작업 폴더> <CSV 폴더>    (세 프로세스로 약 30분)
# radiation_room_fine.sh의 답은 온도만 정해졌고, 난류 에너지 (튜토리얼의 처음 값 0.1)는 아직 답의 약 세 배다 (보고서 137n).
# 옆벽은 칸이 굵어서 (0.44 m) 벽 법칙을 쓴다.
set -euo pipefail
WORK=$(realpath "$1")
OUTPUT=$(realpath -m "$2")
TOOLS=$(cd "$(dirname "$0")" && pwd)
PARTS=3
export WM_PROJECT_DIR=/usr/share/openfoam
mkdir -p "$OUTPUT"
if [ ! -d "$WORK/room/4000" ]; then
    echo "$WORK/room has no result 4000; run radiation_room_fine.sh first" >&2
    exit 1
fi
cp -r "$WORK/room" "$WORK/settled"
cd "$WORK/settled"
rm -r processor*

python3 -I - <<'PYTHON'
import re

LAWS = {"nut": "type nutkWallFunction; value uniform 0;", "k": "type kqRWallFunction; value uniform 0.01;"}
for name, law in LAWS.items():
    with open(f"4000/{name}") as file:
        text = file.read()
    start = text.index("boundaryField")
    edges, count = re.subn(r"(\n    fixedWalls\s*\{).*?(\n    \})", lambda found: f"{found[1]}\n        {law}{found[2]}", text[start:], flags=re.S)
    if count != 1:
        raise ValueError(f"4000/{name} has no fixedWalls")
    with open(f"4000/{name}", "w") as file:
        file.write(text[:start] + edges)
PYTHON
sed -i 's/^endTime .*/endTime 5000;/' system/controlDict
decomposePar -latestTime > split.log
mpirun -np $PARTS buoyantSimpleFoam -parallel > settle.log
# 난류 에너지를 절반으로 줄여 답보다 조금 높은 곳에서 다시 시작하고, 완화를 푼다.
python3 -I - <<'PYTHON'
import glob, re

for path in glob.glob("processor*/5000/k"):
    with open(path) as file:
        text = file.read()
    found = re.search(r"internalField.*?\(\n(.*?)\n\)", text, re.S)
    halves = "\n".join(f"{float(value) / 2:.6g}" for value in found[1].split())
    with open(path, "w") as file:
        file.write(text[:found.start(1)] + halves + text[found.end(1):])
PYTHON
sed -i 's/^\( *"(k|omega|R)" *\)0*\.[0-9]*;/\10.8;/' system/fvSolution
sed -i 's/^endTime .*/endTime 7500;/' system/controlDict
mpirun -np $PARTS buoyantSimpleFoam -parallel > finish.log
reconstructPar -latestTime > join.log
python3 -I "$TOOLS/radiation_room_read.py" "$WORK/settled" 7500 "$OUTPUT/radiation_room_settled"
