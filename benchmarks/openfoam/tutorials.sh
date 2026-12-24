#!/usr/bin/env bash
# OpenFOAM 튜토리얼을 그대로 (그리고 칸을 나눠) 풀고 칸 값을 CSV로 쓴다. long_openfoam_tutorials.jl의 기준 자료를 만든다.
# 쓰임: tutorials.sh <비어 있는 작업 폴더> <CSV 폴더>    (저장소 루트에서 실행. 네 프로세스로 약 90분)
# 사면체 격자를 만드는 파이썬 (numpy, tetgen)을 PYTHON에 준다. 예: python3 -m venv v && v/bin/pip install numpy tetgen, PYTHON=v/bin/python
# 준비: Ubuntu 24.04에서 apt-get install openfoam (1912). 튜토리얼은 openfoam-examples 꾸러미를 풀어 쓴다:
#   Docker 이미지는 /usr/share/doc을 설치하지 않으므로 apt-get download openfoam-examples 뒤에 dpkg-deb -x로 푼다.
# 주의: 1912는 function object를 켜면 멈춘다 (IOstream "sha1" 오류). controlDict에서 functions를 뺀다.
set -euo pipefail
WORK=$(realpath -m "$1")
OUTPUT=$(realpath -m "$2")
TOOLS=$(cd "$(dirname "$0")" && pwd)
PYTHON=$(command -v "${PYTHON:-python3}")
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

# prepare <튜토리얼> <새 폴더> <칸을 나누는 수> <끝 시각> <쓰는 간격> [시간 간격을 나누는 수, 기본: 칸과 같음]
prepare() {
    cp -r "$WORK/examples/$1" "$WORK/$2"
    python3 -I - "$WORK/$2" "$3" "$4" "$5" "${6:-$3}" <<'PYTHON'
import re, sys
case, factor, end, interval, steps = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4], int(sys.argv[5])
path = case + "/system/blockMeshDict"
text = open(path).read()
text = re.sub(r"(hex \([\d ]+\)\s*)\((\d+) (\d+) 1\)", lambda m: f"{m[1]}({int(m[2]) * factor} {int(m[3]) * factor} 1)", text)
open(path, "w").write(text)
path = case + "/system/controlDict"
text = open(path).read()
text = re.sub(r"(?m)^deltaT\s+([\d.e-]+);", lambda m: f"deltaT {float(m[1]) / steps};", text)
settings = {"startFrom": "startTime", "startTime": "0", "endTime": end, "writeInterval": interval,
            "writeFormat": "ascii", "writePrecision": "10", "writeCompression": "off"}
if factor > 1 and "rhoCentralFoam" not in text:
    settings.update({"maxCo": "0.5", "maxAlphaCo": "0.5"})
for name, value in settings.items():
    text = re.sub(rf"(?m)^{name}\s.*", f"{name} {value};", text)
if "adjustable" not in text:
    text = re.sub(r"(?m)^writeControl\s.*", "writeControl runTime;", text)
open(path, "w").write(text + "\n#remove (functions)\n")
PYTHON
}

# prepare_obstacle <새 폴더> <변마다 칸 수>: 3D 튜토리얼. 저절로 나누는 격자 대신 고른 격자로 푼다.
prepare_obstacle() {
    cp -r "$WORK/examples/$OBSTACLE" "$WORK/$1"
    cp -r "$WORK/$1/0.orig" "$WORK/$1/0"
    sed -i "s/(32 32 32)/($2 $2 $2)/" "$WORK/$1/system/blockMeshDict"
    sed -i 's/^dynamicFvMesh .*/dynamicFvMesh staticFvMesh;/' "$WORK/$1/constant/dynamicMeshDict"
    sed -i 's/^endTime .*/endTime 0.4;/; s/^writeInterval .*/writeInterval 0.2;/; s/^writePrecision .*/writePrecision 8;/' "$WORK/$1/system/controlDict"
    echo '#remove (functions)' >> "$WORK/$1/system/controlDict"
}

# prepare_waves <튜토리얼> <새 폴더> <칸을 나누는 수>
prepare_waves() {
    cp -r "$WORK/examples/$1" "$WORK/$2"
    cp -r "$WORK/$2/0.orig" "$WORK/$2/0"
    sed -i -E "s/\(500 1 ([0-9]+)\)/($((500 * $3)) 1 $((WAVE_ROWS * $3)))/" "$WORK/$2/system/blockMeshDict"
    sed -i 's/^writeInterval .*/writeInterval 0.15;/; s/^endTime .*/endTime 21;/' "$WORK/$2/system/controlDict"
    echo '#remove (functions)' >> "$WORK/$2/system/controlDict"
}

# prepare_sloshing <새 폴더> <칸을 나누는 수> <수면이 지나는 칸 줄의 물 비율> <끝 시각> <가장 큰 Courant 수>
# 튜토리얼의 처음 물은 수면이 칸의 중간을 지나면 칸 수에 따라 양이 달라진다. 수면이 지나는 줄에 비율을 넣어 물의 양을 똑같이 만든다.
prepare_sloshing() {
    cp -r "$WORK/examples/$SLOSHING" "$WORK/$1"
    python3 -I - "$WORK/$1" "$2" "$3" "$4" "$5" <<'PYTHON'
import re, sys
case, factor, share, end, courant = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5]
path = case + "/system/blockMeshDict.m4"
text = open(path).read()
text = re.sub(r"define\((Nb|Nhlc|Nh|Nhuc), (\d+)\)", lambda m: f"define({m[1]}, {int(m[2]) * factor})", text)
open(path, "w").write(text)
path = case + "/system/setFieldsDict"
text = open(path).read()
place = text.rindex(");", 0, text.rindex(");") + 2)
row = "boxToCell { box (-100 -100 -0.2) (100 100 0.1); fieldValues ( volScalarFieldValue alpha.water %s ); }\n" % share
if factor == 1:
    row = row.replace("-0.2)", "-0.3)").replace("100 0.1)", "100 0.3)")
open(path, "w").write(text[:place] + row + text[place:])
path = case + "/system/controlDict"
text = open(path).read()
settings = {"writeInterval": "0.1", "endTime": end, "deltaT": "0.001", "maxCo": courant, "maxAlphaCo": courant, "writeCompression": "off"}
for name, value in settings.items():
    text = re.sub(rf"(?m)^{name}\s.*", f"{name} {value};", text)
open(path, "w").write(text + "\n#remove (functions)\n")
PYTHON
    (cd "$WORK/$1" && m4 system/blockMeshDict.m4 > system/blockMeshDict)
}

# prepare_mixer <새 폴더> <칸을 나눈 수>
prepare_mixer() {
    cp -r "$WORK/examples/$MIXER" "$WORK/$1"
    perl -0pi -e "s/define\((Nr|Ni|NR|Na), (\\d+)\)/'define(' . \$1 . ', ' . \$2 * $2 . ')'/ge" "$WORK/$1/system/blockMeshDict.m4"
    echo '#remove (functions)' >> "$WORK/$1/system/controlDict"
    (cd "$WORK/$1" && m4 system/blockMeshDict.m4 > system/blockMeshDict)
}

# prepare_capillary <새 폴더> <너비의 칸 수>
prepare_capillary() {
    cp -r "$WORK/examples/$CAPILLARY" "$WORK/$1"
    sed -i "s/(20 400 1)/($2 $((20 * $2)) 1)/" "$WORK/$1/system/blockMeshDict"
    sed -i 's/^writeInterval .*/writeInterval 0.01;/' "$WORK/$1/system/controlDict"
    echo '#remove (functions)' >> "$WORK/$1/system/controlDict"
}

# prepare_heater <새 폴더> "<x y z 칸 수>" [대류 식, 기본: 튜토리얼의 upwind]
# 튜토리얼의 칸 (30 10 10)은 영역의 경계를 칸 중심으로 골라 의도한 상자와 어긋난다. (40 16 20)이면 한 변이 5 mm이고 경계가 정확히 맞는다.
prepare_heater() {
    cp -r "$WORK/examples/$HEATER" "$WORK/$1"
    sed -i "s/(30 10 10)/($2)/" "$WORK/$1/system/blockMeshDict"
    echo '#remove (functions)' >> "$WORK/$1/system/controlDict"
    if [ -n "${3:-}" ]; then
        for region in bottomWater topAir; do
            sed -i -E "s/(div\(phi,(U|h)\)) .*/\1 Gauss $3 grad(\2);/" "$WORK/$1/system/$region/fvSchemes"
        done
    fi
}

solve_heater() {
    cd "$WORK/$1"
    blockMesh > log.blockMesh 2>&1
    topoSet > log.topoSet 2>&1
    cp -r 0.orig 0
    splitMeshRegions -cellZones -overwrite > log.split 2>&1
    for region in heater leftSolid rightSolid; do rm -f 0/$region/{nut,alphat,epsilon,k,U,p_rgh}; done
    for region in bottomWater topAir heater leftSolid rightSolid; do changeDictionary -region $region > log.change.$region 2>&1; done
    chtMultiRegionFoam > log.solver 2>&1
}

# prepare_polymer <새 폴더>: 점탄성 유체의 관로. 답은 칸 하나의 속도를 1초마다 적은 것이다.
prepare_polymer() {
    cp -r "$WORK/examples/$POLYMER" "$WORK/$1"
    sed "s/END_TIME/25/" "$WORK/$1/system/controlDict.template" > "$WORK/$1/system/controlDict"
    sed "s/LAMINAR_MODEL/Maxwell/" "$WORK/$1/constant/turbulenceProperties.template" > "$WORK/$1/constant/turbulenceProperties"
    echo '#remove (functions)' >> "$WORK/$1/system/controlDict"
}

# prepare_weir <새 폴더> <칸을 나누는 수> <끝 시각>: 둑을 넘는 물. Nuri의 자유 수면에는 난류 모형이 없으므로 모형을 끈다.
# 튜토리얼의 중심 차분은 모형을 끄면 발산한다. 그래서 대류를 2차 상류 차분으로 바꾼다.
prepare_weir() {
    prepare $WEIR "$1" "$2" "$3" 2
    cp -r "$WORK/$1/0.orig" "$WORK/$1/0"
    sed -i -E 's/simulationType\s+RAS;/simulationType laminar;/' "$WORK/$1/constant/turbulenceProperties"
    sed -i 's/div(rhoPhi,U)  Gauss linear;/div(rhoPhi,U)  Gauss linearUpwind grad(U);/' "$WORK/$1/system/fvSchemes"
}

# solve <폴더> <풀이 프로그램>
solve() {
    cd "$WORK/$1"
    blockMesh > log.blockMesh 2>&1
    if [ -f system/topoSetDict ]; then
        topoSet > log.topoSet 2>&1
    fi
    if [ -f createObstacle.setSet ]; then
        subsetMesh -overwrite c0 -patch walls > log.subsetMesh 2>&1
    fi
    if [ -f system/setFieldsDict ]; then
        [ ! -f 0/alpha.water.orig ] || cp 0/alpha.water.orig 0/alpha.water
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
OFFSET=incompressible/nonNewtonianIcoFoam/offsetCylinder
OBSTACLE=multiphase/interFoam/laminar/damBreakWithObstacle
WAVES=multiphase/interFoam/laminar/waves
FLANGE=basic/laplacianFoam/flange
SHOCKS=compressible/rhoCentralFoam
SLOSHING=multiphase/interFoam/laminar/sloshingTank2D
CAPILLARY=multiphase/interFoam/laminar/capillaryRise
MIXER=incompressible/pimpleFoam/laminar/mixerVesselAMI2D
POLYMER=incompressible/pimpleFoam/laminar/planarPoiseuille
HEATER=heatTransfer/chtMultiRegionFoam/multiRegionHeater
POROUS=incompressible/pisoFoam/laminar/porousBlockage
WEIR=multiphase/interFoam/RAS/weirOverflow
prepare $CAVITY/cavity cavity 1 0.5 0.5
prepare $CAVITY/cavity cavity_x4 4 0.5 0.5
prepare $CAVITY/cavityClipped cavity_clipped 1 0.6 0.6
prepare $CAVITY/cavityClipped cavity_clipped_x4 4 0.6 0.6
prepare $CAVITY/cavityGrade cavity_graded 1 0.7 0.7
prepare $BENARD benard_cells 1 1000 1000
prepare $BENARD benard_cells_x3 3 1000 1000
prepare $DAM dam_break 1 0.4 0.2
prepare $DAM dam_break_x3 3 0.4 0.2
prepare_obstacle dam_break_with_obstacle 32
prepare_obstacle dam_break_with_obstacle_x2 64
for factor in 1 2; do
    suffix=$([ $factor = 1 ] || echo _x$factor)
    WAVE_ROWS=75 prepare_waves $WAVES/stokesI waves_stokes_first$suffix $factor
    WAVE_ROWS=55 prepare_waves $WAVES/stokesII waves_stokes_second$suffix $factor
done
prepare $OFFSET offset_cylinder 1 2 2
# 이 풀이 프로그램은 점성의 기울기를 명시적으로 푼다. 칸을 나누면 시간 간격을 훨씬 더 줄여야 발산하지 않는다 (칸 2배에서 50분의 1).
prepare $OFFSET offset_cylinder_x2 2 2 2 50
prepare $POROUS porous_blockage 1 300 0.5
prepare $SHOCKS/shockTube shock_tube 1 0.007 0.007
cp -r "$WORK/shock_tube/0.orig" "$WORK/shock_tube/0"
for factor in 1 2; do
    suffix=$([ $factor = 1 ] || echo _x$factor)
    prepare $SHOCKS/obliqueShock oblique_shock$suffix $factor 10 10
    prepare $SHOCKS/forwardStep forward_step$suffix $factor 4 4
    prepare $SHOCKS/wedge15Ma5 wedge$suffix $factor 0.2 0.2
done
prepare $POROUS porous_blockage_x3 3 300 0.5
for name in cavity cavity_clipped cavity_graded cavity_x4 cavity_clipped_x4; do (solve $name icoFoam); done
(solve benard_cells buoyantBoussinesqPimpleFoam) &
(solve benard_cells_x3 buoyantBoussinesqPimpleFoam) &
(solve dam_break interFoam) &
(solve dam_break_x3 interFoam) &
for job in $(jobs -p); do wait "$job"; done
for name in waves_stokes_first waves_stokes_first_x2 waves_stokes_second waves_stokes_second_x2; do (solve $name interFoam) & done
for job in $(jobs -p); do wait "$job"; done
(solve dam_break_with_obstacle interFoam) &
(solve dam_break_with_obstacle_x2 interFoam) &
(solve offset_cylinder nonNewtonianIcoFoam) &
(solve offset_cylinder_x2 nonNewtonianIcoFoam) &
(solve porous_blockage pisoFoam) &
(solve porous_blockage_x3 pisoFoam) &
for job in $(jobs -p); do wait "$job"; done

prepare_sloshing sloshing_tank 1 0.333333 40 0.5
prepare_sloshing sloshing_tank_x2 2 0.666667 40 0.5
prepare_sloshing sloshing_tank_x2_small_step 2 0.666667 8 0.1
prepare_capillary capillary_rise 20
prepare_capillary capillary_rise_coarse 10
WATER="sloshing_tank sloshing_tank_x2 sloshing_tank_x2_small_step capillary_rise capillary_rise_coarse"
for name in $WATER; do (solve $name interFoam) & done
for job in $(jobs -p); do wait "$job"; done
for name in $WATER; do julia --startup-file=no "$TOOLS/export_liquid_center.jl" "$WORK/$name" "$OUTPUT/$name.csv"; done

prepare_mixer mixer_vessel 1
prepare_mixer mixer_vessel_x2 2
prepare_mixer mixer_vessel_x4 4
MIXERS="mixer_vessel mixer_vessel_x2 mixer_vessel_x4"
for name in $MIXERS; do (solve $name pimpleFoam) & done
for job in $(jobs -p); do wait "$job"; done
for name in $MIXERS; do julia --startup-file=no "$TOOLS/export_mixer.jl" "$WORK/$name" "$OUTPUT/$name.csv" "$OUTPUT/${name}_history.csv"; done

prepare_polymer planar_poiseuille
(solve planar_poiseuille pimpleFoam)
julia --startup-file=no "$TOOLS/export_center_speed.jl" "$WORK/planar_poiseuille" "$OUTPUT/planar_poiseuille.csv"

prepare_weir weir_overflow 1 60
prepare_weir weir_overflow_x2 2 40
for name in weir_overflow weir_overflow_x2; do (solve $name interFoam) & done
for job in $(jobs -p); do wait "$job"; done
for name in weir_overflow weir_overflow_x2; do julia --startup-file=no "$TOOLS/export_weir.jl" "$WORK/$name" "$OUTPUT/$name.csv"; done

prepare_heater multi_region_heater "30 10 10"
prepare_heater multi_region_heater_5mm "40 16 20"
prepare_heater multi_region_heater_5mm_linear "40 16 20" linearUpwind
HEATERS="multi_region_heater multi_region_heater_5mm multi_region_heater_5mm_linear"
for name in $HEATERS; do (solve_heater $name) & done
for job in $(jobs -p); do wait "$job"; done
for name in $HEATERS; do julia --startup-file=no "$TOOLS/export_regions.jl" "$WORK/$name" "$OUTPUT/${name}_history.csv" "$WORK/$name.csv"; done
cp "$WORK/multi_region_heater_5mm.csv" "$OUTPUT/"

for name in shock_tube oblique_shock oblique_shock_x2 forward_step forward_step_x2 wedge wedge_x2; do (solve $name rhoCentralFoam) & done
for job in $(jobs -p); do wait "$job"; done

for name in cavity cavity_x4; do export_case $name $name 0.5 U; done
export_case shock_tube shock_tube 0.007 rho U p
for name in oblique_shock oblique_shock_x2; do export_case $name $name 10 rho U p; done
export_case forward_step forward_step 4 rho U p
EVERY=7 export_case forward_step_x2 forward_step_x2 4 rho U p
for name in wedge wedge_x2; do export_case $name $name 0.2 rho U p; done
for name in cavity_clipped cavity_clipped_x4; do export_case $name $name 0.6 U; done
export_case cavity_graded cavity_graded 0.7 U
for name in benard_cells benard_cells_x3; do export_case $name $name 1000 U T; done
for name in dam_break dam_break_x3; do
    for time in 0.2 0.4; do export_case $name ${name}_$time $time alpha.water; done
done
for name in offset_cylinder offset_cylinder_x2; do export_case $name $name 2 U p; done
# 소용돌이가 자란 뒤 (100~300초)의 평균 속도와 뒤쪽 점 (3, 0)의 기록
for name in porous_blockage porous_blockage_x3; do
    julia --startup-file=no "$TOOLS/export_wake.jl" "$WORK/$name" "$OUTPUT/$name.csv" "$OUTPUT/${name}_history.csv" 100 3 0
done
for name in dam_break_with_obstacle dam_break_with_obstacle_x2; do
    for time in 0.2 0.4; do julia --startup-file=no "$TOOLS/export_blocks.jl" "$WORK/$name" "$OUTPUT/${name}_$time.csv" $time alpha.water 0.03125; done
done
for factor in "" _x2; do
    julia --startup-file=no "$TOOLS/export_levels.jl" "$WORK/waves_stokes_first$factor" "$OUTPUT/waves_stokes_first$factor.csv" 0.75 2 5 7.5 10 14
    julia --startup-file=no "$TOOLS/export_levels.jl" "$WORK/waves_stokes_second$factor" "$OUTPUT/waves_stokes_second$factor.csv" 0.55 2 5 7.5 10 14
done

# 플랜지: 튜토리얼 격자의 겉면이 Nuri의 형상이 된다. 가는 기준은 같은 겉면을 사면체로 채운 격자다.
cp -r "$WORK/examples/$FLANGE" "$WORK/flange"
echo '#remove (functions)' >> "$WORK/flange/system/controlDict"
(cd "$WORK/flange" && ansysToFoam flange.ans -scale 0.001 > log.mesh 2>&1)
cp -r "$WORK/flange" "$WORK/flange_fine"
"$PYTHON" "$TOOLS/flange_mesh.py" "$WORK/flange" "$OUTPUT/flange.stl" "$WORK/flange_fine/fine.msh"
(cd "$WORK/flange_fine" && rm -r constant/polyMesh && gmshToFoam fine.msh > log.mesh 2>&1)
sed -i 's/^deltaT .*/deltaT 0.01;/; s/^writeInterval .*/writeInterval 0.5;/' "$WORK/flange_fine/system/controlDict"
for name in flange flange_fine; do (cd "$WORK/$name" && laplacianFoam > log.solver 2>&1); done
for time in 0.5 3; do
    EVERY=7 export_case flange flange_$time $time T
    EVERY=100 export_case flange_fine flange_fine_$time $time T
done
