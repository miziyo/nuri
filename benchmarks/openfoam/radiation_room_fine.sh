#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam/hotRadiationRoom을 벽까지 가는 칸 (276,768칸, kOmegaSST)으로 풀어 long_openfoam_radiation.jl의 기준 자료를 만든다.
# 쓰임: radiation_room_fine.sh <비어 있는 작업 폴더> <CSV 폴더>    (세 프로세스로 약 80분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼은 벽 법칙만 쓰는 굵은 칸 (약 0.1 m)이라 500 K 상자를 감싼 자연 대류의 얇은 층을 풀지 못한다 (보고서 137j).
# 벽에 닿은 칸은 상자 옆과 바닥, 천장 모두 약 3 mm이다. 벽 조건, 공기의 성질, 복사는 튜토리얼 그대로다.
# 튜토리얼의 완화로는 공기가 아주 천천히 데워진다. 그래서 흐름이 잡힌 뒤 (1,000번) 엔탈피와 G의 완화를 푼다.
# 난류 에너지도 아주 천천히 줄어든다. 4,000번에서 멈추면 답의 약 세 배다. 그 값을 기준으로 쓴 것이 잘못이었다 (보고서 137n).
set -euo pipefail
WORK=$(realpath -m "$1")
OUTPUT=$(realpath -m "$2")
TOOLS=$(cd "$(dirname "$0")" && pwd)
PARTS=3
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
cd "$WORK/room"

python3 -I - <<'PYTHON'
import os, re


def change(path, *pairs):
    with open(path) as file:
        text = file.read()
    for pattern, new in pairs:
        text, count = re.subn(pattern, new, text, flags=re.S)
        if count == 0:
            raise ValueError(f"{path} has no {pattern}")
    with open(path, "w") as file:
        file.write(text)


def two_sided(growth):
    return f"((0.5 0.5 {growth}) (0.5 0.5 {1 / growth:.6g}))"


# 튜토리얼의 칸 수마다: 새 칸 수와 늘어나는 비율. 상자와 바깥벽 쪽이 가늘다.
ALONG = {"5": (14, "0.025"), "10": (28, two_sided(40)), "80": (34, "400")}
ACROSS = {"5": (14, "0.025"), "10": (28, two_sided(40)), "40": (32, "300")}
UPWARD = {"5": (20, two_sided(25)), "15": (32, two_sided(60))}


def refine(found):
    chosen = [table[count] for table, count in zip((ALONG, ACROSS, UPWARD), found.groups())]
    return "({} {} {}) simpleGrading ({} {} {})".format(*(row[0] for row in chosen), *(row[1] for row in chosen))


change("system/blockMeshDict", (r"\(\s*(\d+)\s+(\d+)\s+(\d+)\) simpleGrading \(1 1 1\)", refine))
os.rename("0/epsilon", "0/omega")
# 튜토리얼의 k = 0.1, ε = 0.01에서 ω = ε/(0.09 k)
change("0/omega", ("epsilon;", "omega;"), (r"\[0 2 -3", "[0 0 -1"), ("epsilonWallFunction", "omegaWallFunction"), (r"0\.01", "1.11"))
change("0/k", (r"type\s+kqRWallFunction;\s*value\s+uniform 0\.1;", "type fixedValue; value uniform 1e-10;"))
change("0/nut", ("nutkWallFunction", "nutLowReWallFunction"))
change("constant/turbulenceProperties", ("kEpsilon", "kOmegaSST"))
change("system/fvSchemes", (r"div\(phi,(U|h|K)\)\s+bounded Gauss upwind", r"div(phi,\1) bounded Gauss limitedLinear 1"), (r"div\(phi,epsilon\)", "div(phi,omega)"))
with open("system/fvSchemes", "a") as file:
    file.write("wallDist { method meshWave; }\n")
change("system/fvSolution", (r"residualControl\s*\{.*?\}", ""), (r"\|epsilon", "|omega"), (r"solver\s+PCG;\s*preconditioner\s+DIC;", "solver GAMG; smoother DICGaussSeidel;"),
       (r"tolerance\s+1e-0\d;", "tolerance 1e-08;"), (r"(\n\s*U\s+)0\.2;", r"\g<1>0.3;"), (r"(\n\s*h\s+)0\.2;", r"\g<1>0.9;"), (r"(\n\s*G\s+)0\.7;", r"\g<1>0.9;"))
change("system/controlDict", (r"startFrom\s+\w+;", "startFrom latestTime;"), (r"endTime\s+\d+;", "endTime 1000;"), (r"writeInterval\s+\d+;", "writeInterval 500;"), (r"writeFormat\s+\w+;", "writeFormat ascii;"))
PYTHON
cat > system/decomposeParDict <<EOF
FoamFile { version 2.0; format ascii; class dictionary; object decomposeParDict; }
numberOfSubdomains $PARTS;
method simple;
simpleCoeffs { n ($PARTS 1 1); delta 0.001; }
EOF
blockMesh > mesh.log
decomposePar > split.log
mpirun -np $PARTS buoyantSimpleFoam -parallel > start.log
sed -i 's/^\( *h *\)0\.9;/\10.98;/; s/^\( *G *\)0\.9;/\11;/' system/fvSolution
sed -i 's/^endTime .*/endTime 4000;/' system/controlDict
mpirun -np $PARTS buoyantSimpleFoam -parallel > solve.log
reconstructPar -latestTime > join.log
rm -r processor*
# 여기까지는 온도만 정해지고 난류 에너지 (튜토리얼의 처음 값 0.1)는 아직 답의 약 세 배다. 옆벽은 칸이 굵어서 (0.44 m) 벽 법칙을 쓴다.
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
python3 -I "$TOOLS/radiation_room_read.py" "$WORK/room" 7500 "$OUTPUT/radiation_room_fine"
