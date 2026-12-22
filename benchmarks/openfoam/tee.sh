#!/usr/bin/env bash
# 갈라진 관 (examples/step/pipe_tee.step과 같은 모양)의 정상 층류를 OpenFOAM icoFoam (15 s까지) + snappyHexMesh로 푼다.
# simpleFoam은 쓰지 않는다: 같은 격자에서 곧은 관 부분의 압력 기울기가 해석해보다 25% 컸다 (원인 모름, icoFoam은 맞음).
# 주관: 지름 10 mm, 축 x, x = 0..60 mm. 가지: 지름 10 mm, 축 y, x = 30 mm, 끝 y = 30 mm.
# 유입 x = 0: 발달한 포물선, 평균 속도 0.01 m/s (ν = 1e-6 m²/s, Re 100). 유출 두 곳: 압력 0.
# 쓰임: tee.sh <STL 폴더> <작업 폴더> [칸 크기 mm, 기본 0.5]
# STL 폴더에는 wall.stl, inlet.stl, run.stl, branch.stl (m)이 있어야 한다 (write_tee_stl.jl이 만든다).
# 결과: 포트마다 유량과 넓이 평균 압력을 표준 출력에 쓴다.
set -euo pipefail
STL=$1
CASE=$2
H=${3:-0.5}
mkdir -p "$CASE/system" "$CASE/constant/triSurface" "$CASE/0"
cp "$STL"/{wall,inlet,run,branch}.stl "$CASE/constant/triSurface/"
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }
# 포트 면이 칸 면과 겹치지 않게 상자를 조금 넓힌다.
CELLS() { awk -v a="$1" -v h="$H" 'BEGIN { printf "%d", a / h + 0.5 }'; }

{ HEADER dictionary blockMeshDict; cat <<EOT
scale 0.001;
vertices ((-2.13 -6.13 -6.13) (61.87 -6.13 -6.13) (61.87 31.87 -6.13) (-2.13 31.87 -6.13)
          (-2.13 -6.13 5.87) (61.87 -6.13 5.87) (61.87 31.87 5.87) (-2.13 31.87 5.87));
blocks (hex (0 1 2 3 4 5 6 7) ($(CELLS 64) $(CELLS 38) $(CELLS 12)) simpleGrading (1 1 1));
boundary ( outside { type patch; faces ((0 4 7 3) (2 6 5 1) (1 5 4 0) (3 7 6 2) (0 3 2 1) (4 5 6 7)); } );
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary surfaceFeatureExtractDict
for name in wall inlet run branch; do
    echo "$name.stl { extractionMethod extractFromSurface; includedAngle 150; subsetFeatures { nonManifoldEdges yes; openEdges yes; } }"
done
} > "$CASE/system/surfaceFeatureExtractDict"

{ HEADER dictionary snappyHexMeshDict; cat <<EOT
castellatedMesh true;
snap true;
addLayers false;
geometry
{
    wall.stl { type triSurfaceMesh; name wall; }
    inlet.stl { type triSurfaceMesh; name inlet; }
    run.stl { type triSurfaceMesh; name run; }
    branch.stl { type triSurfaceMesh; name branch; }
}
castellatedMeshControls
{
    maxLocalCells 4000000; maxGlobalCells 8000000; minRefinementCells 0; nCellsBetweenLevels 3;
    maxLoadUnbalance 0.1; allowFreeStandingZoneFaces true; resolveFeatureAngle 30;
    features ( { file "wall.eMesh"; level 0; } );
    refinementSurfaces
    {
        wall { level (0 0); patchInfo { type wall; } }
        inlet { level (0 0); patchInfo { type patch; } }
        run { level (0 0); patchInfo { type patch; } }
        branch { level (0 0); patchInfo { type patch; } }
    }
    refinementRegions {}
    locationInMesh (0.01011 0.00013 0.00017);
}
snapControls { nSmoothPatch 3; tolerance 2.0; nSolveIter 100; nRelaxIter 5; nFeatureSnapIter 15; explicitFeatureSnap true; implicitFeatureSnap false; }
addLayersControls { relativeSizes true; layers {}; expansionRatio 1; finalLayerThickness 0.3; minThickness 0.1; nGrow 0; featureAngle 60; nRelaxIter 3; nSmoothSurfaceNormals 1; nSmoothNormals 3; nSmoothThickness 10; maxFaceThicknessRatio 0.5; maxThicknessToMedialRatio 0.3; minMedialAxisAngle 90; nBufferCellsNoExtrude 0; nLayerIter 50; }
meshQualityControls { #includeEtc "caseDicts/meshQualityDict" nSmoothScale 4; errorReduction 0.75; }
mergeTolerance 1e-6;
EOT
} > "$CASE/system/snappyHexMeshDict"

PORT_SUM() { # 이름, 포트, 연산, 필드
    echo "$1 { type surfaceFieldValue; libs (fieldFunctionObjects); writeControl timeStep; writeInterval 50; log false; writeFields false; regionType patch; name $2; operation $3; fields ($4); }"
}
{ HEADER dictionary controlDict; cat <<EOT
application icoFoam;
startFrom latestTime;
startTime 0;
stopAt endTime;
endTime 15;
deltaT $(awk -v h="$H" 'BEGIN { printf "%g", 15 / int(15 / (0.04 * h)) }');
writeControl timeStep;
writeInterval 100000;
writeFormat ascii;
writePrecision 10;
timeFormat general;
runTimeModifiable false;
functions
{
$(for port in inlet run branch; do PORT_SUM "flow_$port" "$port" sum phi; PORT_SUM "pressure_$port" "$port" areaAverage p; done)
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
    p { solver GAMG; smoother GaussSeidel; tolerance 1e-10; relTol 0.01; }
    pFinal { \$p; relTol 0; }
    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-12; relTol 0.01; }
}
PISO { nCorrectors 2; nNonOrthogonalCorrectors 1; }
EOT
} > "$CASE/system/fvSolution"

{ HEADER dictionary transportProperties; echo "transportModel Newtonian;"; echo "nu 1e-6;"; } > "$CASE/constant/transportProperties"

{ HEADER volVectorField U; cat <<EOT
dimensions [0 1 -1 0 0 0 0];
internalField uniform (0.005 0 0);
boundaryField
{
    inlet { type exprFixedValue; value uniform (0.01 0 0); valueExpr "vector(max(0, 0.02*(1 - (sqr(pos().y()) + sqr(pos().z()))/sqr(0.005))), 0, 0)"; }
    "(run|branch)" { type zeroGradient; }
    wall { type noSlip; }
}
EOT
} > "$CASE/0/U"

{ HEADER volScalarField p; cat <<EOT
dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{
    inlet { type zeroGradient; }
    "(run|branch)" { type fixedValue; value uniform 0; }
    wall { type zeroGradient; }
}
EOT
} > "$CASE/0/p"

cd "$CASE"
blockMesh > log.blockMesh
surfaceFeatureExtract > log.features
snappyHexMesh -overwrite > log.snappyHexMesh
checkMesh > log.checkMesh || true
icoFoam > log.icoFoam
grep -E "cells:|Max non-orth|max skew" log.checkMesh
for port in inlet run branch; do
    echo "$port flow_m3_s $(tail -1 postProcessing/flow_$port/0/surfaceFieldValue.dat | awk '{print $2}') pressure_m2_s2 $(tail -1 postProcessing/pressure_$port/0/surfaceFieldValue.dat | awk '{print $2}')"
done
