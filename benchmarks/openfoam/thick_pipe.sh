#!/usr/bin/env bash
# 두꺼운 벽을 가진 관의 유체와 고체를 함께 풀어 (chtMultiRegionSimpleFoam) 작업 126의 문제를 OpenFOAM으로 푼다. 축대칭 5° 쐐기 격자.
# 관: 안지름 10 mm, 바깥지름 16 mm, 길이 40 mm. 유입: 발달한 포물선, 레이놀즈 수 5, 온도 300 K. 바깥 면 301 K. 고체의 양 끝은 단열.
# 유체는 앞뒤로 3 mm씩 단열 벽을 더 지난다. 기준해 (thick_pipe_reference.jl)와 같다.
# 쓰임: thick_pipe.sh <작업 폴더> <고체/유체 열전도율 비> <페클레 수> [칸 크기 mm, 기본 0.125]
# OpenFOAM: Ubuntu 24.04 apt의 1912 (WM_PROJECT_DIR=/usr/share/openfoam).
# 결과: 출구의 섞인 온도와 안쪽 벽의 평균 온도 (유입 0, 바깥 면 1로 나눈 값).
set -euo pipefail
TOOLS=$(cd "$(dirname "$0")" && pwd)
CASE=$1
RATIO=$2
PECLET=$3
H=${4:-0.125}
mkdir -p "$CASE"/system/{fluid,solid} "$CASE"/constant/{fluid,solid} "$CASE"/0/{fluid,solid}
HEADER() { printf 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    object %s;\n}\n' "$1" "$2"; }
CELLS() { awk -v a="$1" -v h="$H" 'BEGIN { printf "%d", a / h + 0.5 }'; }
U=5e-4
HEAT=$(awk -v p="$PECLET" 'BEGIN { print p / 5 * 0.6 / 1e-3 }')   # 비열: Pe = Re ν ρ c / k
SOLID=$(awk -v r="$RATIO" 'BEGIN { print 0.6 * r }')

{ HEADER dictionary blockMeshDict; echo "scale 0.001;"; echo "vertices ("
for x in -3 0 40 43; do
    awk -v x=$x -v t=0.0436609429 'BEGIN { printf "(%g 0 0) (%g 5 %.10g) (%g 5 %.10g) (%g 8 %.10g) (%g 8 %.10g)\n", x, x, -5*t, x, 5*t, x, -8*t, x, 8*t }'
done
cat <<EOT
);
blocks
(
    hex (0 5 6 1 0 5 7 2) fluid ($(CELLS 3) $(CELLS 5) 1) simpleGrading (1 1 1)
    hex (5 10 11 6 5 10 12 7) fluid ($(CELLS 40) $(CELLS 5) 1) simpleGrading (1 1 1)
    hex (10 15 16 11 10 15 17 12) fluid ($(CELLS 3) $(CELLS 5) 1) simpleGrading (1 1 1)
    hex (6 11 13 8 7 12 14 9) solid ($(CELLS 40) $(CELLS 3) 1) simpleGrading (1 1 1)
);
boundary
(
    inlet { type patch; faces ((0 1 2 0)); }
    outlet { type patch; faces ((15 16 17 15)); }
    sleeve { type wall; faces ((1 6 7 2) (11 16 17 12)); }
    ends { type patch; faces ((6 8 9 7) (11 13 14 12)); }
    outside { type wall; faces ((8 13 14 9)); }
    back { type wedge; faces ((0 5 6 1) (5 10 11 6) (10 15 16 11) (6 11 13 8)); }
    front { type wedge; faces ((0 5 7 2) (5 10 12 7) (10 15 17 12) (7 12 14 9)); }
    axis { type empty; faces ((0 5 5 0) (5 10 10 5) (10 15 15 10)); }
);
EOT
} > "$CASE/system/blockMeshDict"

{ HEADER dictionary controlDict; cat <<EOT
application chtMultiRegionSimpleFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime 1500;
deltaT 1;
writeControl timeStep;
writeInterval 1500;
writeFormat ascii;
writePrecision 12;
timeFormat general;
runTimeModifiable false;
EOT
} > "$CASE/system/controlDict"
{ HEADER dictionary fvSchemes; echo "ddtSchemes {} gradSchemes {} divSchemes {} laplacianSchemes {} interpolationSchemes {} snGradSchemes {}"; } > "$CASE/system/fvSchemes"
{ HEADER dictionary fvSolution; } > "$CASE/system/fvSolution"
{ HEADER dictionary fvSchemes; cat <<EOT
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes { default none; div(phi,U) Gauss linear; div(phi,h) Gauss linear; div(phi,K) Gauss linear; div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
EOT
} > "$CASE/system/fluid/fvSchemes"
{ HEADER dictionary fvSolution; cat <<EOT
solvers
{
    rho { solver PCG; preconditioner DIC; tolerance 1e-10; relTol 0; }
    p_rgh { solver PCG; preconditioner DIC; tolerance 1e-14; relTol 0.001; }
    "(U|h)" { solver PBiCGStab; preconditioner DILU; tolerance 1e-14; relTol 0.001; }
}
SIMPLE { momentumPredictor yes; nNonOrthogonalCorrectors 0; frozenFlow no; }
relaxationFactors { fields { p_rgh 0.3; rho 1; } equations { U 0.7; h 1; } }
EOT
} > "$CASE/system/fluid/fvSolution"
{ HEADER dictionary fvSchemes; cat <<EOT
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes { default none; }
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
EOT
} > "$CASE/system/solid/fvSchemes"
{ HEADER dictionary fvSolution; cat <<EOT
solvers { h { solver PCG; preconditioner DIC; tolerance 1e-14; relTol 0.001; } }
SIMPLE { nNonOrthogonalCorrectors 0; }
relaxationFactors { equations { h 1; } }
EOT
} > "$CASE/system/solid/fvSolution"

{ HEADER dictionary regionProperties; echo "regions ( fluid (fluid) solid (solid) );"; } > "$CASE/constant/regionProperties"
{ HEADER uniformDimensionedVectorField g; echo "dimensions [0 1 -2 0 0 0 0]; value (0 0 0);"; } > "$CASE/constant/g"
cp "$CASE/constant/g" "$CASE/constant/fluid/g"
{ HEADER dictionary turbulenceProperties; echo "simulationType laminar;"; } > "$CASE/constant/fluid/turbulenceProperties"
{ HEADER dictionary thermophysicalProperties; cat <<EOT
thermoType { type heRhoThermo; mixture pureMixture; transport const; thermo hConst; equationOfState rhoConst; specie specie; energy sensibleEnthalpy; }
mixture
{
    specie { molWeight 18; }
    equationOfState { rho 1000; }
    thermodynamics { Cp $HEAT; Hf 0; }
    transport { mu 1e-3; Pr $(awk -v c="$HEAT" 'BEGIN { print 1e-3 * c / 0.6 }'); }
}
EOT
} > "$CASE/constant/fluid/thermophysicalProperties"
{ HEADER dictionary thermophysicalProperties; cat <<EOT
thermoType { type heSolidThermo; mixture pureMixture; transport constIso; thermo hConst; equationOfState rhoConst; specie specie; energy sensibleEnthalpy; }
mixture
{
    specie { molWeight 27; }
    equationOfState { rho 1000; }
    thermodynamics { Cp 1000; Hf 0; }
    transport { kappa $SOLID; }
}
EOT
} > "$CASE/constant/solid/thermophysicalProperties"
{ HEADER dictionary radiationProperties; echo "radiation off; radiationModel none;"; } | tee "$CASE/constant/fluid/radiationProperties" > "$CASE/constant/solid/radiationProperties"

COUPLED() { echo "type compressible::turbulentTemperatureCoupledBaffleMixed; Tnbr T; kappaMethod $1; value uniform 300.5;"; }
SHARED='"(back|front)" { type wedge; } axis { type empty; }'
{ HEADER volVectorField U; cat <<EOT
dimensions [0 1 -1 0 0 0 0]; internalField uniform ($U 0 0);
boundaryField
{
    inlet { type exprFixedValue; value uniform ($U 0 0); valueExpr "vector(max(0, 2*$U*(1 - sqr(pos().y()/0.005))), 0, 0)"; }
    outlet { type zeroGradient; }
    "(fluid_to_solid|sleeve)" { type noSlip; }
    $SHARED
}
EOT
} > "$CASE/0/fluid/U"
{ HEADER volScalarField p_rgh; echo "dimensions [1 -1 -2 0 0 0 0]; internalField uniform 1e5; boundaryField { inlet { type fixedFluxPressure; value uniform 1e5; } outlet { type fixedValue; value uniform 1e5; } fluid_to_solid { type fixedFluxPressure; value uniform 1e5; } sleeve { type fixedFluxPressure; value uniform 1e5; } $SHARED }"; } > "$CASE/0/fluid/p_rgh"
{ HEADER volScalarField p; echo "dimensions [1 -1 -2 0 0 0 0]; internalField uniform 1e5; boundaryField { \"(inlet|outlet|fluid_to_solid|sleeve)\" { type calculated; value uniform 1e5; } $SHARED }"; } > "$CASE/0/fluid/p"
{ HEADER volScalarField T; echo "dimensions [0 0 0 1 0 0 0]; internalField uniform 300.5; boundaryField { inlet { type fixedValue; value uniform 300; } outlet { type zeroGradient; } sleeve { type zeroGradient; } fluid_to_solid { $(COUPLED fluidThermo) } $SHARED }"; } > "$CASE/0/fluid/T"
{ HEADER volScalarField T; echo "dimensions [0 0 0 1 0 0 0]; internalField uniform 300.5; boundaryField { ends { type zeroGradient; } outside { type fixedValue; value uniform 301; } solid_to_fluid { $(COUPLED solidThermo) } \"(back|front)\" { type wedge; } }"; } > "$CASE/0/solid/T"
{ HEADER volScalarField p; echo "dimensions [1 -1 -2 0 0 0 0]; internalField uniform 1e5; boundaryField { \"(ends|outside|solid_to_fluid)\" { type calculated; value uniform 1e5; } \"(back|front)\" { type wedge; } }"; } > "$CASE/0/solid/p"

# turbulent_thick_pipe.py는 여기까지의 파일에서 유체 쪽만 난류로 바꿔 푼다.
if [ -n "${PREPARE_ONLY:-}" ]; then exit 0; fi

cd "$CASE"
blockMesh > log.blockMesh
splitMeshRegions -cellZones -overwrite > log.split
chtMultiRegionSimpleFoam > log.solve
julia "$TOOLS/thick_pipe_values.jl" . "$(CELLS 40)" "$(CELLS 3)" "$(CELLS 5)" "$(CELLS 3)" "$RATIO"
