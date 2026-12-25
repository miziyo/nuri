#!/usr/bin/env bash
# simpleFoam/airFoil2D와 simpleFoam/mixerVessel2D를 Nuri와 같은 난류 모형으로 풀어 long_openfoam_aerodynamic.jl의 기준 자료를 만든다.
# 쓰임: aerodynamic_tutorials.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 두 프로세스로 약 1시간)
# 준비: Ubuntu 24.04의 openfoam (1912)와 openfoam-examples 꾸러미. 자세한 것은 tutorials.sh에 적었다.
# - airfoil: 칸을 두 번 나눈다 (171,520칸). 튜토리얼은 Spalart-Allmaras이고, 여기서는 realizableKE를 쓴다. 들어오는 k와 ε은 난류 세기 1 %와 튜토리얼의 ν_t (0.14 m²/s)로 정했다.
# - mixer_blades: 튜토리얼처럼 kEpsilon. 날개와 방해판에 두께를 준 극좌표 격자다. 풀이의 한계 (1e-7)에 닿으면 k와 ε이 멈추므로 한계를 1e-12로 줄인다.
#   멈춘 유체에서 시작하면 난류가 아주 천천히 자리 잡는다 (토크가 10,000번 뒤에도 18 % 컸다). 그래서 28,080칸의 답을 112,320칸으로 옮겨 이어 푼다.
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
find "$WORK/examples" -name '*.gz' -exec gunzip -q {} +
TUTORIALS="$WORK/examples/incompressible/simpleFoam"

# change <파일> <sed 식...>
change() {
    local file=$1
    shift
    for expression in "$@"; do sed -i -E "$expression" "$file"; done
}

cp -r "$TUTORIALS/airFoil2D" "$WORK/airfoil"
cd "$WORK/airfoil"
python3 -I "$TOOLS/refine_airfoil.py" . fine.msh 2
rm -r constant/polyMesh
gmshToFoam fine.msh > log.mesh 2>&1
change constant/polyMesh/boundary '/walls/,/\}/ s/type( +)patch/type\1wall/' '/frontAndBack/,/\}/ s/type( +)patch/type\1empty/'
change constant/turbulenceProperties 's/(RASModel +)\w+;/\1realizableKE;/'
change system/controlDict 's/^endTime .*/endTime 4000;/' 's/^writeInterval .*/writeInterval 1000;/'
change system/fvSchemes 's/^( *)div\(phi,nuTilda\).*/\1div(phi,k) bounded Gauss limitedLinear 1;\n\1div(phi,epsilon) bounded Gauss limitedLinear 1;/'
change system/fvSolution 's/nuTilda/"(k|epsilon)"/'
for entry in "k 0.1014 2 -2 kqRWallFunction" "epsilon 0.00661 2 -3 epsilonWallFunction"; do
    read -r name value length time wall <<< "$entry"
    sed -E -e "s/object( +)nut;/object\1$name;/" -e "s/^dimensions .*/dimensions [0 $length $time 0 0 0 0];/" -e "s/0\.14;/$value;/" \
           -e "s/nut\w*WallFunction/$wall/" -e "s/uniform 0;/uniform $value;/" 0/nut > "0/$name"
done
change 0/nut 's/nut\w*WallFunction/nutkWallFunction/'
simpleFoam > log.solver 2>&1 &

# solve_mixer <폴더> <칸을 나누는 수> <반복 수> [시작할 답의 폴더]
solve_mixer() {
    cp -r "$TUTORIALS/mixerVessel2D" "$WORK/$1"
    cd "$WORK/$1"
    python3 -I "$TOOLS/mixer_mesh.py" "$2" system/blockMeshDict
    blockMesh > log.mesh 2>&1
    change system/controlDict "s/^endTime .*/endTime $3;/" "s/^writeInterval .*/writeInterval $3;/"
    change system/fvSolution 's/tolerance( +)1e-0[78];/tolerance\1 1e-12;/' 's/^( *)U( +)0\.5;/\1U\2 0.7;/' 's/^( *)(k|epsilon)( +)0\.5;/\1\2\3 0.8;/'
    if [ $# -gt 3 ]; then
        mapFields "../$4" -consistent -sourceTime latestTime > log.map 2>&1
    fi
    simpleFoam > log.solver 2>&1
}
(solve_mixer mixer_coarse 1 8000 && solve_mixer mixer 2 12000 mixer_coarse) &
for job in $(jobs -p); do wait "$job"; done

last_time() { find "$WORK/$1" -maxdepth 1 -name '[1-9]*' -printf '%f\n' | sort -g | tail -n 1; }
julia --startup-file=no "$TOOLS/export_wall_pressure.jl" "$WORK/airfoil" "$OUTPUT/airfoil.csv" "$(last_time airfoil)" walls 1e-5
julia --startup-file=no "$TOOLS/export_cells.jl" "$WORK/mixer" "$WORK/mixer.csv" "$(last_time mixer)" U k nut
python3 -I "$TOOLS/mixer_profile.py" "$WORK/mixer.csv" "$OUTPUT/mixer_blades.csv"
