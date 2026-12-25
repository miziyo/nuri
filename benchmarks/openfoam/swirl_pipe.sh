#!/usr/bin/env bash
# OpenFOAM 튜토리얼 simpleFoam/pipeCyclic을 축대칭 쐐기 (5°, 길이 400칸, 반지름 40칸)로 풀어 long_openfoam_buoyant.jl의 기준 자료를 만든다.
# 쓰임: swirl_pipe.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 1분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 튜토리얼의 90° 조각은 쓰지 않는다. 회전 대칭 경계 (cyclicAMI)가 만나는 축에서 난류 에너지가 0.4 m²/s²까지 생긴다 (들어오는 값은 0.004).
# 그대로 도는 유체에는 변형이 없으므로 이 난류는 가짜다. 마찰이 약 2배가 된다.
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
cp -r "$WORK/package/tree/usr/share/doc/openfoam-examples/examples/incompressible/simpleFoam/pipeCyclic" "$WORK/case"
find "$WORK/case" -name '*.gz' -exec gunzip -q {} +
cp -r "$WORK/case/0.orig" "$WORK/case/0"

python3 -I - "$WORK/case" <<'PYTHON'
import math, re, sys

case = sys.argv[1]
half = math.radians(2.5)
y, z = 0.5 * math.sin(half), 0.5 * math.cos(half)
mesh = open(f"{case}/system/blockMeshDict").read()
open(f"{case}/system/blockMeshDict", "w").write(mesh[:mesh.index("scale")] + f"""scale 1;
vertices ((0 0 0) (10 0 0) (10 {-y} {z}) (0 {-y} {z}) (10 {y} {z}) (0 {y} {z}));
blocks (hex (0 1 1 0 3 2 4 5) (400 1 40) simpleGrading (1 1 1));
edges ();
boundary
(
    inlet {{ type patch; faces ((0 3 5 0)); }}
    outlet {{ type patch; faces ((1 1 4 2)); }}
    side1 {{ type wedge; faces ((0 1 2 3)); }}
    side2 {{ type wedge; faces ((0 5 4 1)); }}
    walls {{ type wall; faces ((3 2 4 5)); }}
    axis {{ type empty; faces ((0 1 1 0)); }}
);
""")
# 반지름 방향으로 고른 칸이므로 유입 면의 중심을 바로 안다 (삼각형인 첫 칸은 꼭짓점의 평균).
edges = [0.5 * n / 40 * math.cos(half) for n in range(41)]
centers = [2 * edges[1] / 3] + [(a + b) / 2 for a, b in zip(edges[1:], edges[2:])]
inflow = "\n".join(f"(1 {2 * center} 0)" for center in centers)
for name in ("U", "k", "epsilon", "nut", "p", "nuTilda"):
    path = f"{case}/0/{name}"
    text = open(path).read().replace('#includeEtc "caseDicts/setConstraintTypes"', "side1 { type wedge; }\n    side2 { type wedge; }\n    axis { type empty; }")
    if name == "U":
        start = text.index("inlet\n", text.index("boundaryField"))
        end = text.index("\n    }", text.index("value ", start))
        text = text[:start] + f"inlet\n    {{\n        type fixedValue;\n        value nonuniform List<vector> 40\n(\n{inflow}\n);" + text[end:]
    open(path, "w").write(text)
control = open(f"{case}/system/controlDict").read()
control = re.sub(r"\nfunctions\n\{.*?\n\}", "", control, flags=re.S)
control = re.sub(r"endTime\s+\d+;", "endTime 3000;", control)
open(f"{case}/system/controlDict", "w").write(re.sub(r"writeInterval\s+\d+;", "writeInterval 500;", control))
PYTHON
(cd "$WORK/case" && blockMesh > mesh.log && simpleFoam > solve.log)

python3 -I - "$WORK/case" "$OUTPUT/pipe_cyclic.csv" <<'PYTHON'
import math, os, re, sys

case, output = sys.argv[1:]
last = max((name for name in os.listdir(case) if name.isdigit()), key=int)
text = open(f"{case}/{last}/U").read()
body = text[text.index("internalField"):text.index("boundaryField")]
speeds = [tuple(map(float, row.split())) for row in re.findall(r"^\(([^()]+)\)$", body, re.M)]
assert len(speeds) == 16000, len(speeds)
edges = [0.5 * n / 40 for n in range(41)]
# 쐐기 칸의 중심은 넓이로 센 평균 반지름이다.
centers = [2 / 3 * (b**3 - a**3) / (b**2 - a**2) for a, b in zip(edges, edges[1:])]
with open(output, "w") as file:
    file.write("x,r,U_axial,U_swirl\n")
    for column in (39, 119, 199, 279, 359):
        for row, center in enumerate(centers):
            axial, side, _ = speeds[row * 400 + column]
            file.write(f"{(column + 0.5) / 40:.4f},{center:.5f},{axial:.5f},{-side:.5f}\n")
PYTHON
