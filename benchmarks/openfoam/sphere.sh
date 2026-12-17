#!/usr/bin/env bash
# 구 (지름 1 m, 중심 원점) 주위 정상 층류를 OpenFOAM simpleFoam + snappyHexMesh로 푼다.
# 영역: x ∈ [−4, 12], y, z ∈ [−4, 4] m, 유입 u = 1 m/s (x 최소), 유출 (x 최대), 옆면 미끄럼 벽 (Nuri와 같음).
# 쓰임: sphere.sh <동점성 계수 nu> <작업 폴더> [배경 칸 크기 단계 수 L, 기본 3]
# 격자: 배경 h₀ = 0.25 m, 구 둘레 상자 단계 2 (h = 1/16), 구 표면 단계 L (기본 3: h = 1/32).
# 결과: <작업 폴더>/postProcessing/forceCoeffs/0/coefficient.dat 의 마지막 줄 Cd.
set -euo pipefail
NU=$1
CASE=$2
LEVEL=${3:-3}
mkdir -p "$CASE/system" "$CASE/constant/triSurface" "$CASE/0"
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }

{ HEADER dictionary blockMeshDict; cat <<EOT
scale 1;
vertices ((-4 -4 -4) (12 -4 -4) (12 4 -4) (-4 4 -4) (-4 -4 4) (12 -4 4) (12 4 4) (-4 4 4));
blocks (hex (0 1 2 3 4 5 6 7) (64 32 32) simpleGrading (1 1 1));
boundary
(
    inlet { type patch; faces ((0 4 7 3)); }
    outlet { type patch; faces ((2 6 5 1)); }
    sides { type symmetry; faces ((1 5 4 0) (3 7 6 2) (0 3 2 1) (4 5 6 7)); }
);
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary snappyHexMeshDict; cat <<EOT
castellatedMesh true;
snap true;
addLayers false;
geometry
{
    sphere { type searchableSphere; centre (0 0 0); radius 0.5; }
    near { type searchableBox; min (-1.5 -1.5 -1.5); max (4 1.5 1.5); }
}
castellatedMeshControls
{
    maxLocalCells 4000000; maxGlobalCells 8000000; minRefinementCells 0; nCellsBetweenLevels 3;
    maxLoadUnbalance 0.1; allowFreeStandingZoneFaces true; resolveFeatureAngle 30;
    features ();
    refinementSurfaces { sphere { level ($LEVEL $LEVEL); patchInfo { type wall; } } }
    refinementRegions { near { mode inside; levels ((1E15 2)); } }
    locationInMesh (-3.3 2.1 1.7);
}
snapControls { nSmoothPatch 3; tolerance 2.0; nSolveIter 50; nRelaxIter 5; nFeatureSnapIter 10; }
addLayersControls { relativeSizes true; layers {}; expansionRatio 1; finalLayerThickness 0.3; minThickness 0.1; nGrow 0; featureAngle 60; nRelaxIter 3; nSmoothSurfaceNormals 1; nSmoothNormals 3; nSmoothThickness 10; maxFaceThicknessRatio 0.5; maxThicknessToMedialRatio 0.3; minMedialAxisAngle 90; nBufferCellsNoExtrude 0; nLayerIter 50; }
meshQualityControls { #includeEtc "caseDicts/mesh/generation/meshQualityDict" }
mergeTolerance 1e-6;
EOT
} > "$CASE/system/snappyHexMeshDict"

{ HEADER dictionary controlDict; cat <<EOT
application simpleFoam;
startFrom latestTime;
startTime 0;
stopAt endTime;
endTime 5000;
deltaT 1;
writeControl timeStep;
writeInterval 5000;
writeFormat ascii;
writePrecision 10;
timeFormat general;
runTimeModifiable false;
functions
{
    forceCoeffs
    {
        type forceCoeffs;
        libs (forces);
        writeControl timeStep;
        writeInterval 10;
        patches (sphere);
        rho rhoInf;
        rhoInf 1;
        CofR (0 0 0);
        liftDir (0 1 0);
        dragDir (1 0 0);
        pitchAxis (0 0 1);
        magUInf 1;
        lRef 1;
        Aref 0.7853981634;
    }
}
EOT
} > "$CASE/system/controlDict"

{ HEADER dictionary fvSchemes; cat <<EOT
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); div((nuEff*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
wallDist { method meshWave; }
EOT
} > "$CASE/system/fvSchemes"

{ HEADER dictionary fvSolution; cat <<EOT
solvers
{
    p { solver GAMG; smoother GaussSeidel; tolerance 1e-9; relTol 0.01; }
    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-10; relTol 0.01; }
}
SIMPLE
{
    consistent yes;
    nNonOrthogonalCorrectors 1;
    residualControl { p 1e-6; U 1e-7; }
}
relaxationFactors { equations { U 0.9; } fields { p 1; } }
EOT
} > "$CASE/system/fvSolution"

{ HEADER dictionary decomposeParDict; echo "numberOfSubdomains 4;"; echo "method scotch;"; } > "$CASE/system/decomposeParDict"
{ HEADER dictionary transportProperties; echo "transportModel Newtonian;"; echo "nu $NU;"; } > "$CASE/constant/transportProperties"
{ HEADER dictionary momentumTransport; echo "simulationType laminar;"; } > "$CASE/constant/momentumTransport"
{ HEADER dictionary turbulenceProperties; echo "simulationType laminar;"; } > "$CASE/constant/turbulenceProperties"

{ HEADER volVectorField U; cat <<EOT
dimensions [0 1 -1 0 0 0 0];
internalField uniform (1 0 0);
boundaryField
{
    inlet { type fixedValue; value uniform (1 0 0); }
    outlet { type zeroGradient; }
    sides { type symmetry; }
    sphere { type noSlip; }
}
EOT
} > "$CASE/0/U"

{ HEADER volScalarField p; cat <<EOT
dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{
    inlet { type zeroGradient; }
    outlet { type fixedValue; value uniform 0; }
    sides { type symmetry; }
    sphere { type zeroGradient; }
}
EOT
} > "$CASE/0/p"

cd "$CASE"
blockMesh > log.blockMesh 2>&1
snappyHexMesh -overwrite > log.snappyHexMesh 2>&1
checkMesh > log.checkMesh 2>&1 || true
simpleFoam > log.simpleFoam 2>&1
grep -E "^SIMPLE solution converged" log.simpleFoam || true
tail -1 postProcessing/forceCoeffs/0/coefficient.dat
