#!/usr/bin/env bash
# 3D 뚜껑 공동 (정육면체 1 m, 뚜껑 z = 1에서 u = 1 m/s)을 OpenFOAM icoFoam (비정상 PISO, 층류)으로
# 정상 상태까지 푼다.
# 쓰임: cavity3d.sh <칸 수 N> <동점성 계수 nu> <작업 폴더> <끝 시각 s> [프로세스 수, 기본 1]
# 주의: simpleFoam (SIMPLEC, bounded Gauss linear)으로 푼 첫 시도는 y 대칭이 깨진 해 (뚜껑 아래 칸 속도가
#       대칭 위치끼리 3% 다름)를 냈다. icoFoam 해는 대칭이고 Nuri와 0.1% 안에서 맞는다 (2026-12-17, 32³).
# 결과: <작업 폴더>/<마지막 시각>/C, U (칸 중심 좌표와 속도, ASCII). 비교 스크립트가 읽는다.
# 이산화: 대류 Gauss linear (2차 중심), 확산 Gauss linear corrected. Nuri와 같은 균일 N³ 격자.
set -euo pipefail
N=$1
NU=$2
CASE=$3
END_TIME=$4
PROCS=${5:-1}
DT=$(python3 -c "print(0.32 / $N)")
mkdir -p "$CASE/system" "$CASE/constant" "$CASE/0"
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }

{ HEADER dictionary blockMeshDict; cat <<EOT
scale 1;
vertices ((0 0 0) (1 0 0) (1 1 0) (0 1 0) (0 0 1) (1 0 1) (1 1 1) (0 1 1));
blocks (hex (0 1 2 3 4 5 6 7) ($N $N $N) simpleGrading (1 1 1));
boundary
(
    lid { type wall; faces ((4 5 6 7)); }
    walls { type wall; faces ((0 3 2 1) (0 4 7 3) (2 6 5 1) (1 5 4 0) (3 7 6 2)); }
);
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary controlDict; cat <<EOT
application icoFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime $END_TIME;
deltaT $DT;
writeControl runTime;
writeInterval $END_TIME;
writeFormat ascii;
writePrecision 10;
timeFormat general;
runTimeModifiable false;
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
    p { solver GAMG; smoother GaussSeidel; tolerance 1e-9; relTol 0; }
    pFinal { \$p; }
    U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-10; relTol 0; }
}
PISO { nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }
EOT
} > "$CASE/system/fvSolution"

{ HEADER dictionary transportProperties; echo "transportModel Newtonian;"; echo "nu $NU;"; } > "$CASE/constant/transportProperties"
{ HEADER dictionary momentumTransport; echo "simulationType laminar;"; } > "$CASE/constant/momentumTransport"
{ HEADER dictionary turbulenceProperties; echo "simulationType laminar;"; } > "$CASE/constant/turbulenceProperties"

{ HEADER volVectorField U; cat <<EOT
dimensions [0 1 -1 0 0 0 0];
internalField uniform (0 0 0);
boundaryField
{
    lid { type fixedValue; value uniform (1 0 0); }
    walls { type noSlip; }
}
EOT
} > "$CASE/0/U"

{ HEADER volScalarField p; cat <<EOT
dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{
    lid { type zeroGradient; }
    walls { type zeroGradient; }
}
EOT
} > "$CASE/0/p"

{ HEADER dictionary decomposeParDict; echo "numberOfSubdomains $PROCS;"; echo "method scotch;"; } > "$CASE/system/decomposeParDict"

cd "$CASE"
blockMesh > log.blockMesh 2>&1
if [ "$PROCS" -gt 1 ]; then
    decomposePar > log.decomposePar 2>&1
    mpirun --oversubscribe -np "$PROCS" icoFoam -parallel > log.icoFoam 2>&1
    reconstructPar -latestTime > log.reconstructPar 2>&1
else
    icoFoam > log.icoFoam 2>&1
fi
postProcess -func writeCellCentres -latestTime > log.cellCentres 2>&1
tail -3 log.icoFoam | head -1
