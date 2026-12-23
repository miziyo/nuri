#!/usr/bin/env bash
# 가는 관이 큰 통을 지나는 형상 (examples/step/pipe_tank.step)의 층류를 OpenFOAM icoFoam으로 푼다. 축대칭이라 5° 쐐기 격자를 쓴다.
# 관: 지름 4 mm, x = 0..40 mm. 통: 지름 16 mm, x = 12..28 mm. 유입: 발달한 포물선, 물 (ν = 1e-6 m²/s). 유출: 압력 0.
# 쓰임: pipe_tank.sh <작업 폴더> <레이놀즈 수> [칸 크기 mm, 기본 0.125] [끝 시각 s, 기본 6] [모양: tank 또는 pipe, 기본 tank]
# 모양이 pipe이면 통이 없는 곧은 관이다. 압력 강하를 이론 32 ν U L/D²와 비교해 설정을 확인한다.
# 걸리는 시간: 칸 0.125 mm는 몇 분, 0.0833 mm는 20분쯤이다. 정상에 닿는 시각은 Re 100에서 2.5 s, Re 300에서 1.5 s쯤이다.
# 결과: 압력 강하 / 밀도 (m²/s²)와 축 위의 속도를 표준 출력에 쓴다.
set -euo pipefail
CASE=$1
RE=$2
H=${3:-0.125}
END=${4:-6}
SHAPE=${5:-tank}
mkdir -p "$CASE/system" "$CASE/constant" "$CASE/0"
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }
CELLS() { awk -v a="$1" -v h="$H" 'BEGIN { printf "%d", a / h + 0.5 }'; }
U=$(awk -v re="$RE" 'BEGIN { printf "%.10g", re * 1e-6 / 0.004 }')
TILT=0.0436609429  # tan 2.5°

# 꼭짓점: x 자리마다 축, 관 벽 (z −, +), 통 벽 (z −, +) 다섯 개
{ HEADER dictionary blockMeshDict; echo "scale 0.001;"; echo "vertices ("
for x in 0 12 28 40; do
    awk -v x=$x -v t=$TILT 'BEGIN { printf "(%g 0 0) (%g 2 %.10g) (%g 2 %.10g) (%g 8 %.10g) (%g 8 %.10g)\n", x, x, -2*t, x, 2*t, x, -8*t, x, 8*t }'
done
echo ");"; echo "blocks ("
echo "hex (0 5 6 1 0 5 7 2) core ($(CELLS 12) $(CELLS 2) 1) simpleGrading (1 1 1)"
echo "hex (5 10 11 6 5 10 12 7) core ($(CELLS 16) $(CELLS 2) 1) simpleGrading (1 1 1)"
echo "hex (10 15 16 11 10 15 17 12) core ($(CELLS 12) $(CELLS 2) 1) simpleGrading (1 1 1)"
if [ "$SHAPE" = tank ]; then
    echo "hex (6 11 13 8 7 12 14 9) core ($(CELLS 16) $(CELLS 6) 1) simpleGrading (1 1 1)"
    BACK="(6 11 13 8)"; FRONT="(7 12 14 9)"; WALL="(8 13 14 9) (6 8 9 7) (11 13 14 12)"
else
    BACK=""; FRONT=""; WALL="(6 11 12 7)"
fi
cat <<EOT
);
boundary
(
    inlet { type patch; faces ((0 1 2 0)); }
    outlet { type patch; faces ((15 16 17 15)); }
    wall { type wall; faces ((1 6 7 2) (11 16 17 12) $WALL); }
    back { type wedge; faces ((0 5 6 1) (5 10 11 6) (10 15 16 11) $BACK); }
    front { type wedge; faces ((0 5 7 2) (5 10 12 7) (10 15 17 12) $FRONT); }
    axis { type empty; faces ((0 5 5 0) (5 10 10 5) (10 15 15 10)); }
);
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary controlDict; cat <<EOT
application icoFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime $END;
deltaT $(awk -v h="$H" -v u="$U" -v e="$END" 'BEGIN { printf "%.10g", e / int(e / (0.4 * h * 1e-3 / (2 * u)) + 1) }');
writeControl runTime;
writeInterval $END;
writeFormat ascii;
writePrecision 10;
timeFormat general;
runTimeModifiable false;
functions
{
    inletPressure { type surfaceFieldValue; libs (fieldFunctionObjects); writeControl timeStep; writeInterval 50; log false; writeFields false; regionType patch; name inlet; operation areaAverage; fields (p); }
    inletFlow { type surfaceFieldValue; libs (fieldFunctionObjects); writeControl timeStep; writeInterval 50; log false; writeFields false; regionType patch; name inlet; operation sum; fields (phi); }
    axisVelocity { type probes; libs (sampling); writeControl timeStep; writeInterval 50; interpolationScheme cellPoint; fields (U);
        probeLocations ((0.013 1e-5 0) (0.016 1e-5 0) (0.02 1e-5 0) (0.024 1e-5 0) (0.027 1e-5 0)); }
}
EOT
} > "$CASE/system/controlDict"

{ HEADER dictionary fvSchemes; cat <<EOT
ddtSchemes { default Euler; }
gradSchemes { default Gauss linear; }
divSchemes { default none; div(phi,U) Gauss linear; }
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
EOT
} > "$CASE/system/fvSchemes"

{ HEADER dictionary fvSolution; cat <<EOT
solvers
{
    p { solver PCG; preconditioner { preconditioner GAMG; smoother DICGaussSeidel; tolerance 1e-10; relTol 0.01; } tolerance 1e-11; relTol 0.01; }
    pFinal { \$p; relTol 0; }
    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-12; relTol 0.01; }
}
PISO { nCorrectors 2; nNonOrthogonalCorrectors 0; }
EOT
} > "$CASE/system/fvSolution"

{ HEADER dictionary transportProperties; echo "transportModel Newtonian;"; echo "nu 1e-6;"; } > "$CASE/constant/transportProperties"

{ HEADER volVectorField U; cat <<EOT
dimensions [0 1 -1 0 0 0 0];
internalField uniform (0 0 0);
boundaryField
{
    inlet { type exprFixedValue; value uniform ($U 0 0); valueExpr "vector(max(0, 2*$U*(1 - sqr(pos().y()/0.002))), 0, 0)"; }
    outlet { type zeroGradient; }
    wall { type noSlip; }
    "(back|front)" { type wedge; }
    axis { type empty; }
}
EOT
} > "$CASE/0/U"

{ HEADER volScalarField p; cat <<EOT
dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{
    "(inlet|wall)" { type zeroGradient; }
    outlet { type fixedValue; value uniform 0; }
    "(back|front)" { type wedge; }
    axis { type empty; }
}
EOT
} > "$CASE/0/p"

cd "$CASE"
blockMesh > log.blockMesh
checkMesh > log.checkMesh || true
icoFoam > log.icoFoam
# 유입 면의 압력은 첫 칸 중심의 값이다. 발달한 흐름의 기울기 32 ν U/D²로 반 칸을 더한다.
CORRECTION=$(awk -v u="$U" -v h="$H" 'BEGIN { print 32 * 1e-6 * u / 0.004^2 * h * 1e-3 / 2 }')
echo "Re $RE h $H mm shape $SHAPE cells $(grep -m1 "cells:" log.checkMesh | awk '{print $2}')"
awk -v c="$CORRECTION" '!/^#/ { t[n] = $1; p[n++] = $2 + c } END { printf "pressure_drop_m2_s2 %.8g (끝 시각 %g s, 1 s 전 %.8g)\n", p[n-1], t[n-1], p[int((n - 1) * (1 - 1 / t[n-1]))] }' postProcessing/inletPressure/0/surfaceFieldValue.dat
awk -v u="$U" -v t=$TILT '!/^#/ { q = $2 } END { printf "inlet_mean_velocity_over_U %.6f\n", -q / (4e-6 * t) / u }' postProcessing/inletFlow/0/surfaceFieldValue.dat
tail -1 postProcessing/axisVelocity/0/U | tr -d '()' | awk -v u="$U" '{ printf "axis_velocity_over_U"; for (i = 2; i <= NF; i += 3) printf " %.4f", $i / u; print "" }'
