#!/usr/bin/env bash
# OpenFOAM 튜토리얼 porousSimpleFoam의 angledDuct와 straightDuctImplicit을 풀어 long_openfoam_porous.jl의 기준 자료를 만든다.
# 쓰임: porous_duct.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 1분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# angledDuct는 explicit 쪽을 쓴다. implicit 쪽은 다공질 속의 속도가 칸마다 0.3~160 m/s로 튀고, 압력 강하가 저항 식의 4배다. 칸을 절반으로 줄이면 9배가 된다.
# straightDuctImplicit의 격자 (foamyHexMesh)는 같은 크기의 네모 칸 (2.5~5 mm)으로 바꾼다.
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
TUTORIALS="$WORK/package/tree/usr/share/doc/openfoam-examples/examples/incompressible/porousSimpleFoam"
find "$TUTORIALS" -name '*.gz' -exec gunzip -q {} +

mkdir "$WORK/angled" "$WORK/angled/system" "$WORK/straight"
cp -r "$TUTORIALS/angledDuct/common/0.orig" "$WORK/angled/0"
cp -r "$TUTORIALS/angledDuct/common/constant" "$WORK/angled/"
cp "$TUTORIALS"/angledDuct/explicit/system/{controlDict,fvSchemes,fvSolution} "$WORK/angled/system/"
m4 "$TUTORIALS/angledDuct/common/blockMeshDict.m4" > "$WORK/angled/system/blockMeshDict"
cp -r "$TUTORIALS"/straightDuctImplicit/{0,constant,system} "$WORK/straight/"

python3 -I - "$WORK" <<'PYTHON'
import re, sys

work = sys.argv[1]
corners = " ".join(f"({x} {y} {z})" for x in (-150, 0, 100, 200) for y in (0, 50) for z in (-25, 25))
blocks, patches = "", {"walls": "", "porosityWall": "", "front": "", "back": ""}
for start, (zone, count) in enumerate((("inlet", 30), ("porosity", 20), ("outlet", 20))):
    a, b = 4 * start, 4 * start + 4
    blocks += f"hex ({a} {b} {b + 2} {a + 2} {a + 1} {b + 1} {b + 3} {a + 3}) {zone} ({count} 20 20) simpleGrading (1 1 1)\n"
    sides = f"({a} {b} {b + 1} {a + 1}) ({a + 2} {a + 3} {b + 3} {b + 2}) "
    front, back = f"({a + 1} {b + 1} {b + 3} {a + 3}) ", f"({a} {a + 2} {b + 2} {b}) "
    if zone == "porosity":
        patches["porosityWall"] += sides + front + back
    else:
        patches["walls"] += sides
        patches["front"] += front
        patches["back"] += back
walls = "\n".join(f"{name} {{ type wall; faces ({faces}); }}" for name, faces in patches.items())
open(f"{work}/straight/system/blockMeshDict", "w").write(f"""FoamFile
{{
    version 2.0;
    format ascii;
    class dictionary;
    object blockMeshDict;
}}
scale 0.001;
vertices ({corners});
blocks
(
{blocks});
edges ();
boundary
(
inlet {{ type patch; faces ((0 1 3 2)); }}
outlet {{ type patch; faces ((12 14 15 13)); }}
{walls}
);
""")
for case in ("angled", "straight"):
    control = open(f"{work}/{case}/system/controlDict").read()
    control = re.sub(r"\nfunctions\n\{.*?\n\}", "", control, flags=re.S)
    control = re.sub(r"endTime\s+\d+;", "endTime 400;", control)
    control = re.sub(r"writeInterval\s+\d+;", "writeInterval 400;", control)
    control = re.sub(r"writeFormat\s+\w+;", "writeFormat ascii;", control)
    open(f"{work}/{case}/system/controlDict", "w").write(control)
PYTHON
for case in angled straight; do
    (cd "$WORK/$case" && blockMesh > mesh.log && porousSimpleFoam > solve.log)
done

# 관을 따라 잰 자리 (mm, 다공질의 시작이 0)와 단면의 평균 압력 (m²/s²). 다공질은 한 줄에 5 mm다.
python3 -I - "$WORK" "$OUTPUT/porous_duct.csv" <<'PYTHON'
import re, sys

work, output = sys.argv[1:]
with open(output, "w") as file:
    file.write("angled,s_mm,p\n")
    for case, counts in (("angled", (15, 20, 20)), ("straight", (30, 20, 20))):
        text = open(f"{work}/{case}/400/p").read()
        values = [float(value) for value in re.search(r"List<scalar>\s*\d+\s*\((.*?)\n\)", text, re.S)[1].split()]
        assert len(values) == 400 * sum(counts), len(values)
        first = 0
        for block, count in enumerate(counts):
            for column in range(count):
                mean = sum(values[first + column + count * row] for row in range(400)) / 400
                # 들어오는 토막은 첫 줄 (입구)만 쓴다.
                if block > 0 or column == 0:
                    file.write(f"{int(case == 'angled')},{-150 if block == 0 else 100 * (block - 1) + 5 * column + 2.5},{mean:.3f}\n")
            first += 400 * count
PYTHON
