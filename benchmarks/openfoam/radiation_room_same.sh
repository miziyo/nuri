#!/usr/bin/env bash
# OpenFOAM 튜토리얼 buoyantSimpleFoam/hotRadiationRoom을 Nuri와 같은 방법으로 풀어 long_openfoam_radiation.jl의 기준 자료를 만든다.
# 쓰임: radiation_room_same.sh <비어 있는 작업 폴더> <CSV 폴더>    (한 프로세스로 약 3분)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# 같게 한 것: 고른 칸 0.25 m, Realizable k-ε, 벽 법칙, 상자와 천장의 열전달 계수 (Nuri의 자연 대류 식이 낸 평균 6.6과 3.9 W/(m² K)).
# OpenFOAM의 벽 법칙에는 자연 대류가 없어서 두 계수를 넣어 준다. 바닥의 열은 OpenFOAM의 벽 법칙 (Jayatilleke)이 정한다.
# 그래서 이 자료는 방 안의 흐름과 난류, 바닥의 열, 복사를 견주는 데 쓴다. 상자와 천장의 대류 열을 견주는 데는 쓰지 않는다.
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
cd "$WORK/room"

python3 -I - <<'PYTHON'
import re

CELL_M = 0.25
FILMS = {"box": 6.6, "ceiling": 3.9}


def change(path, *pairs):
    with open(path) as file:
        text = file.read()
    for pattern, new in pairs:
        text, count = re.subn(pattern, new, text, flags=re.S)
        if count == 0:
            raise ValueError(f"{path} has no {pattern}")
    with open(path, "w") as file:
        file.write(text)


# 튜토리얼의 칸 수마다의 길이 (m)
ALONG, ACROSS, UPWARD = {"5": 0.5, "10": 1.0, "80": 8.5}, {"5": 0.5, "10": 1.0, "40": 4.5}, {"5": 0.5, "15": 1.5}


def even(found):
    counts = [round(table[count] / CELL_M) for table, count in zip((ALONG, ACROSS, UPWARD), found.groups())]
    return "({} {} {}) simpleGrading (1 1 1)".format(*counts)


def wall(name):
    if name in FILMS:
        mixing = FILMS[name] * CELL_M / 2 / 1000 - 1.8e-5 / 0.7
        return f"    {name}\n    {{\n        type fixedValue;\n        value uniform {mixing:.6g};\n    }}\n"
    return f"    {name}\n    {{\n        type compressible::alphatJayatillekeWallFunction;\n        Prt 0.85;\n        value uniform 0;\n    }}\n"


change("system/blockMeshDict", (r"\(\s*(\d+)\s+(\d+)\s+(\d+)\) simpleGrading \(1 1 1\)", even))
change("0/alphat", (r"boundaryField.*", "boundaryField\n{\n" + "".join(wall(name) for name in ("box", "floor", "ceiling", "fixedWalls")) + "}\n"))
change("constant/turbulenceProperties", ("kEpsilon", "realizableKE"))
change("system/fvSchemes", (r"div\(phi,(U|h|K)\)\s+bounded Gauss upwind", r"div(phi,\1) bounded Gauss limitedLinear 1"))
change("system/fvSolution", (r"residualControl\s*\{.*?\}", ""), (r"solver\s+PCG;\s*preconditioner\s+DIC;", "solver GAMG; smoother DICGaussSeidel;"),
       (r"tolerance\s+1e-0\d;", "tolerance 1e-08;"), (r"(\n\s*U\s+)0\.2;", r"\g<1>0.3;"), (r"(\n\s*h\s+)0\.2;", r"\g<1>0.98;"), (r"(\n\s*G\s+)0\.7;", r"\g<1>1;"))
change("system/controlDict", (r"endTime\s+\d+;", "endTime 6000;"), (r"writeInterval\s+\d+;", "writeInterval 1000;"), (r"writeFormat\s+\w+;", "writeFormat ascii;"))
PYTHON
blockMesh > mesh.log
buoyantSimpleFoam > solve.log
python3 -I "$TOOLS/radiation_room_read.py" "$WORK/room" 6000 "$OUTPUT/radiation_room_same"
