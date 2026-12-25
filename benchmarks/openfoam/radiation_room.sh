#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam의 hotRadiationRoom을 풀어 long_openfoam_radiation.jl의 기준 자료를 만든다.
# 쓰임: radiation_room.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 20분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼의 멈추는 조건 (잔차 1e-3)에서는 공기가 아직 데워지는 중이다 (935번. 공기가 받는 열 5.7 kW 가운데 4.8 kW가 남는다).
# 그래서 엔탈피의 완화를 0.2에서 0.7로 바꾸고, 멈추는 조건 없이 3,000번 되풀이한다. 나머지는 튜토리얼 그대로다.
set -euo pipefail
WORK=$(realpath -m "$1")
OUTPUT=$(realpath -m "$2")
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

# 벽 (1 상자, 2 바닥, 3 천장, 4 옆벽)마다: 내보내는 복사 − 받는 복사 (W), 공기로 가는 대류 열 (W). 한 변 1 × 1 × 0.5 m인 토막마다: 평균 온도 (K), 평균 G (W/m²)
python3 -I - "$WORK/room" "$OUTPUT" <<'PYTHON'
import re, sys
from collections import defaultdict

case, output = sys.argv[1:]


def content(path):
    text = open(f"{case}/{path}").read()
    return text[text.index("}") + 1:]


def numbers(path):
    text = content(path)
    return [int(value) for value in text[text.index("(") + 1:text.rindex(")")].split()]


points = [tuple(map(float, row.split())) for row in re.findall(r"\(([^()]+)\)", content("constant/polyMesh/points"))]
faces = [[int(value) for value in row.split()] for row in re.findall(r"\d+\(([^()]+)\)", content("constant/polyMesh/faces"))]
owner, neighbour = numbers("constant/polyMesh/owner"), numbers("constant/polyMesh/neighbour")
patches = re.findall(r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", content("constant/polyMesh/boundary"))


def corners(face):
    chosen = [points[number] for number in face]
    return [min(column) for column in zip(*chosen)], [max(column) for column in zip(*chosen)]


# 모든 칸이 축에 나란한 네모다.
lowest, highest = defaultdict(lambda: [1e9] * 3), defaultdict(lambda: [-1e9] * 3)
for number, face in enumerate(faces):
    low, high = corners(face)
    for cell in [owner[number]] + ([neighbour[number]] if number < len(neighbour) else []):
        lowest[cell] = [min(pair) for pair in zip(lowest[cell], low)]
        highest[cell] = [max(pair) for pair in zip(highest[cell], high)]


def values(text, count):
    found = re.search(r"nonuniform List<scalar>\s*\d+\s*\((.*?)\)", text, re.S)
    if found:
        return [float(value) for value in found[1].split()]
    return [float(re.search(r"uniform\s+([-\d.e+]+);", text)[1])] * count


def inside(name):
    text = content(f"3000/{name}")
    return values(text[text.index("internalField"):text.index("boundaryField")], len(lowest))


def on_patch(name, patch, count):
    text = content(f"3000/{name}")
    block = re.search(r"\n    " + patch + r"\s*\{(.*?)\n    \}", text[text.index("boundaryField"):], re.S)[1]
    return values(block[re.search(r"\n\s*value\s", block).start():], count)


temperature, incident = inside("T"), inside("G")
with open(f"{output}/radiation_room_walls.csv", "w") as file:
    file.write("wall,area_m2,radiation_W,convection_W\n")
    assert [name for name, _, _ in patches] == ["box", "floor", "ceiling", "fixedWalls"]
    for number, (name, count, start) in enumerate(patches, 1):
        count, start = int(count), int(start)
        received, mixing = on_patch("qr", name, count), on_patch("alphat", name, count)
        levels = None if name == "fixedWalls" else on_patch("T", name, count)
        area = radiation = convection = 0.0
        for k in range(count):
            low, high = corners(faces[start + k])
            axis = min(range(3), key=lambda d: high[d] - low[d])
            size = 1.0
            for d in range(3):
                if d != axis:
                    size *= high[d] - low[d]
            cell = owner[start + k]
            area += size
            radiation -= received[k] * size
            if levels:
                half = (highest[cell][axis] - lowest[cell][axis]) / 2
                convection += 1000 * (1.8e-5 / 0.7 + mixing[k]) * (levels[k] - temperature[cell]) / half * size
        file.write(f"{number},{area:.4f},{radiation:.2f},{convection:.2f}\n")
totals = defaultdict(lambda: [0.0, 0.0, 0.0])
for cell in range(len(temperature)):
    low, high = lowest[cell], highest[cell]
    volume = (high[0] - low[0]) * (high[1] - low[1]) * (high[2] - low[2])
    middle = [(a + b) / 2 for a, b in zip(low, high)]
    block = totals[int(middle[0]), int(middle[1]), int(2 * middle[2])]
    for k, value in enumerate((1.0, temperature[cell], incident[cell])):
        block[k] += volume * value
with open(f"{output}/radiation_room_air.csv", "w") as file:
    file.write("x_m,y_m,z_m,volume_m3,temperature_K,incident_W_m2\n")
    for (i, j, k), (volume, warmth, light) in sorted(totals.items()):
        file.write(f"{i},{j},{k / 2},{volume:.4f},{warmth / volume:.3f},{light / volume:.2f}\n")
PYTHON
