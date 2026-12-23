#!/usr/bin/env bash
# 댐 붕괴 (물·공기 2상, 닫힌 수조)를 OpenFOAM interFoam (층류, 표면 장력 0)으로 푼다.
# 쓰임: dambreak3d.sh <경우 column|obstacle> <단계 N> <작업 폴더> [벽 noSlip|slip, 기본 noSlip]
# - column: 물기둥 a × 2a (a = 0.146 m), 수조 4a × 4a, y 방향은 칸 4개와 대칭면 (2D 흐름). 칸 h = a/N.
# - obstacle: MARIN 실험 (Kleefsman 외 2005)을 칸 h = 3.22 m/N에 맞춘 것. 수조 N × 5N/16 × 5N/16 칸.
#   물 x > 2 m, 깊이 0.55 m (setFields: 칸 중심 기준). 상자는 27/128 … 33/128 (x), 가운데 ±8/128 (y), 6/128 (z)이다 (단위 3.22 m).
# 결과: 시각 폴더마다 칸 값 (ASCII). extract_dambreak.jl이 읽는다. obstacle N = 128은 약 15 GB를 쓴다.
# Ubuntu 24.04 apt의 OpenFOAM 1912로 돌린다 (WM_PROJECT_DIR=/usr/share/openfoam). conda-forge 2412의 interFoam은 점성력이 약 34% 크다.
set -euo pipefail
KIND=$1
N=$2
CASE=$3
WALL=${4:-noSlip}
mkdir -p "$CASE/system" "$CASE/constant" "$CASE/0"
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }

if [ "$KIND" = column ]; then
    read -r LX LY LZ NX NY NZ < <(python3 -c "a=0.146; n=$N; print(4*a, 4*a/n, 4*a, 4*n, 4, 4*n)")
    WATER="box (-1 -1 -1) (0.146 9 0.292);"
    SIDE=symmetry
    END_TIME=0.4
    WRITE=0.01
else
    read -r LX LY LZ NX NY NZ < <(python3 -c "l=3.22; n=$N; w=l*5/16; print(l, w, w, n, 5*n//16, 5*n//16)")
    WATER="box (2 -9 -9) (9 9 0.55);"
    SIDE=wall
    END_TIME=1.2
    WRITE=0.005
fi

{ HEADER dictionary blockMeshDict; cat <<EOT
scale 1;
vertices ((0 0 0) ($LX 0 0) ($LX $LY 0) (0 $LY 0) (0 0 $LZ) ($LX 0 $LZ) ($LX $LY $LZ) (0 $LY $LZ));
blocks (hex (0 1 2 3 4 5 6 7) ($NX $NY $NZ) simpleGrading (1 1 1));
boundary
(
    walls { type wall; faces ((0 3 2 1) (4 5 6 7) (0 4 7 3) (1 2 6 5)); }
    sides { type $SIDE; faces ((0 1 5 4) (3 7 6 2)); }
    box { type wall; faces (); }
);
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary controlDict; cat <<EOT
application interFoam;
startFrom startTime; startTime 0; stopAt endTime; endTime $END_TIME;
deltaT 1e-4; adjustTimeStep yes; maxCo 0.4; maxAlphaCo 0.4; maxDeltaT 0.01;
writeControl adjustable; writeInterval $WRITE; writeFormat ascii; writePrecision 8; timeFormat general; timePrecision 8;
runTimeModifiable false;
EOT
} > "$CASE/system/controlDict"

{ HEADER dictionary fvSchemes; cat <<EOT
ddtSchemes { default Euler; }
gradSchemes { default Gauss linear; }
divSchemes
{
    div(rhoPhi,U) Gauss linearUpwind grad(U);
    div(phi,alpha) Gauss vanLeer;
    div(phirb,alpha) Gauss linear;
    div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
EOT
} > "$CASE/system/fvSchemes"

{ HEADER dictionary fvSolution; cat <<EOT
solvers
{
    "alpha.water.*" { nAlphaCorr 2; nAlphaSubCycles 1; cAlpha 1; MULESCorr yes; nLimiterIter 5; solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }
    "pcorr.*" { solver PCG; preconditioner DIC; tolerance 1e-5; relTol 0; }
    p_rgh { solver PCG; preconditioner { preconditioner GAMG; smoother DICGaussSeidel; tolerance 1e-7; relTol 0; } tolerance 1e-7; relTol 0.01; }
    p_rghFinal { \$p_rgh; relTol 0; }
    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-6; relTol 0; }
}
PIMPLE { momentumPredictor no; nOuterCorrectors 1; nCorrectors 3; nNonOrthogonalCorrectors 0; pRefPoint (0.001 0.001 $(python3 -c "print($LZ*0.99)")); pRefValue 0; }
EOT
} > "$CASE/system/fvSolution"

{ HEADER dictionary setFieldsDict; cat <<EOT
defaultFieldValues (volScalarFieldValue alpha.water 0);
regions (boxToCell { $WATER fieldValues (volScalarFieldValue alpha.water 1); });
EOT
} > "$CASE/system/setFieldsDict"

{ HEADER dictionary transportProperties; cat <<EOT
phases (water air);
water { transportModel Newtonian; nu 1e-06; rho 1000; }
air { transportModel Newtonian; nu 1.5e-05; rho 1.2; }
sigma 0;
EOT
} > "$CASE/constant/transportProperties"
{ HEADER dictionary turbulenceProperties; echo 'simulationType laminar;'; } > "$CASE/constant/turbulenceProperties"
{ HEADER uniformDimensionedVectorField g; echo 'dimensions [0 1 -2 0 0 0 0]; value (0 0 -9.81);'; } > "$CASE/constant/g"

if [ "$SIDE" = symmetry ]; then
    S='sides { type symmetry; }'
else
    S=''
fi
{ HEADER volVectorField U; echo "dimensions [0 1 -1 0 0 0 0]; internalField uniform (0 0 0); boundaryField { \".*\" { type $WALL; } $S }"; } > "$CASE/0/U"
{ HEADER volScalarField p_rgh; echo "dimensions [1 -1 -2 0 0 0 0]; internalField uniform 0; boundaryField { \".*\" { type fixedFluxPressure; value uniform 0; } $S }"; } > "$CASE/0/p_rgh"
{ HEADER volScalarField alpha.water; echo "dimensions [0 0 0 0 0 0 0]; internalField uniform 0; boundaryField { \".*\" { type zeroGradient; } $S }"; } > "$CASE/0/alpha.water"

cd "$CASE"
blockMesh > log.blockMesh 2>&1
if [ "$KIND" = obstacle ]; then
    H=$(python3 -c "print(3.22/128)")
    python3 - <<EOT > system/topoSetDict
h = $H
mid = $LY / 2
print('''FoamFile { version 2.0; format ascii; class dictionary; object topoSetDict; }
actions
(
    { name fluid; type cellSet; action new; source boxToCell; box (-9 -9 -9) (9 9 9); }
    { name fluid; type cellSet; action subtract; source boxToCell; box (%.9g %.9g -9) (%.9g %.9g %.9g); }
);''' % (27*h, mid-8*h, 33*h, mid+8*h, 6*h))
EOT
    topoSet > log.topoSet 2>&1
    subsetMesh -overwrite fluid -patch box > log.subsetMesh 2>&1
fi
setFields > log.setFields 2>&1
interFoam > log.interFoam 2>&1
tail -4 log.interFoam | head -2
