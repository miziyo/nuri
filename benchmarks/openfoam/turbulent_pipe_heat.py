"""벽이 뜨거운 곧은 관의 난류 열전달을 OpenFOAM buoyantSimpleFoam realizableKE로 푼다. 축대칭이라 5° 쐐기 격자를 쓴다.

길이의 단위는 관 지름 D, 속도의 단위는 평균 속도 U다. 관의 길이는 10 D이고 벽은 처음부터 310 K, 들어오는 유체는 300 K다.
밀도와 점성은 일정하고 중력은 없다. 난류 Prandtl 수는 0.85, 벽은 alphatJayatillekeWallFunction이다.
먼저 simpleFoam으로 흐름을 풀고 (turbulent_pipe_tank.py의 관), 그 흐름에서 시작해 온도를 함께 푼다.
쓰임: python3 turbulent_pipe_heat.py <작업 폴더> <레이놀즈 수> <Prandtl 수> [격자 배율, 기본 1 (관 지름에 80칸)]
결과: 출구에서 (유량 평균 온도 − 300)/10

Ubuntu 24.04의 openfoam 1912 (apt)로 푼다: WM_PROJECT_DIR=/usr/share/openfoam.
"""
import pathlib
import re
import shutil
import subprocess
import sys

import turbulent_pipe_tank as flow

STATIONS = flow.STATIONS
# 비열이 크면 운동 에너지가 온도를 바꾸지 않는다.
SPECIFIC_HEAT = 1e6


def run(case, program, *options):
    name = program + (options[0] if options else "")
    with open(case / f"log.{name}", "w") as log:
        subprocess.run([program, *options], cwd=case, stdout=log, stderr=subprocess.STDOUT, check=True)


def last_folder(case):
    return max((p for p in case.iterdir() if p.name.isdigit() and p.name != "0"), key=lambda p: int(p.name))


def write_heat(case, reynolds, prandtl):
    def field(name, dimensions, start, inlet, outlet, walls):
        flow.write(case / "0" / name, "volScalarField", f"dimensions {dimensions};internalField uniform {start};"
                   f"boundaryField{{inlet{{{inlet}}} outlet{{{outlet}}} walls{{{walls}}} back{{type wedge;}} front{{type wedge;}}}}")

    calculated = "type calculated;value uniform %s;"
    pressure = calculated % "1e5"
    field("p", "[1 -1 -2 0 0 0 0]", "1e5", pressure, pressure, pressure)
    free = "type fixedFluxPressure;value uniform 1e5;"
    field("p_rgh", "[1 -1 -2 0 0 0 0]", "1e5", free, "type fixedValue;value uniform 1e5;", free)
    field("T", "[0 0 0 1 0 0 0]", "300", "type fixedValue;value uniform 300;", "type zeroGradient;", "type fixedValue;value uniform 310;")
    field("alphat", "[1 -1 -1 0 0 0 0]", "0", calculated % 0, calculated % 0, "type compressible::alphatJayatillekeWallFunction;Prt 0.85;value uniform 0;")
    flow.write(case / "constant/g", "uniformDimensionedVectorField", "dimensions [0 1 -2 0 0 0 0];value (0 0 0);")
    flow.write(case / "constant/thermophysicalProperties", "dictionary", f"""thermoType{{type heRhoThermo;mixture pureMixture;transport const;
thermo hConst;equationOfState rhoConst;specie specie;energy sensibleEnthalpy;}}
mixture{{specie{{molWeight 18;}} equationOfState{{rho 1;}} thermodynamics{{Cp {SPECIFIC_HEAT};Hf 0;}} transport{{mu {1 / reynolds};Pr {prandtl};}}}}""")
    flow.write(case / "system/controlDict", "dictionary", """application buoyantSimpleFoam;startFrom startTime;startTime 0;stopAt endTime;endTime 2500;
deltaT 1;writeControl timeStep;writeInterval 500;purgeWrite 1;""")
    schemes = case / "system/fvSchemes"
    schemes.write_text(schemes.read_text().replace("div((nuEff*dev2(T(grad(U)))))", "div(phi,h) bounded Gauss limitedLinear 1;"
                       "div(phi,K) bounded Gauss linear;div(((rho*nuEff)*dev2(T(grad(U)))))"))
    flow.write(case / "system/fvSolution", "dictionary", """solvers{p_rgh{solver GAMG;smoother GaussSeidel;tolerance 1e-9;relTol 0.05;}
"(U|h|k|epsilon)"{solver smoothSolver;smoother symGaussSeidel;tolerance 1e-10;relTol 0.1;}}
SIMPLE{consistent no;nNonOrthogonalCorrectors 0;residualControl{p_rgh 1e-5;U 1e-6;h 1e-7;"(k|epsilon)" 1e-6;}}
relaxationFactors{fields{rho 1;p_rgh 0.3;} equations{U 0.7;h 0.95;".*" 0.7;}}""")


def outlet_rise(case, pipe_cells, axial_cells):
    """출구 면의 유량 평균 온도 (마지막 두 칸에서 늘림)"""
    def values(name):
        text = (last_folder(case) / name).read_text()
        listed = re.search(r"internalField\s+nonuniform[^\n]*\n\d+\n\(\n(.*?)\n\)", text, re.S).group(1)
        return [float(line.strip("()").split()[0]) for line in listed.split("\n")]

    temperature, velocity = values("T"), values("U")
    count = axial_cells[2]
    start = sum(axial_cells[:2]) * pipe_cells

    def bulk(column):
        cells = [(ring, start + ring * count + column) for ring in range(pipe_cells)]
        flux = sum((ring + 0.5) * velocity[cell] for ring, cell in cells)
        return sum((ring + 0.5) * velocity[cell] * temperature[cell] for ring, cell in cells) / flux

    return (1.5 * bulk(count - 1) - 0.5 * bulk(count - 2) - 300) / 10


def main():
    case, reynolds, prandtl = pathlib.Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
    scale = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
    pipe_cells = round(40 * scale)
    axial_cells = [round(60 * scale), round(80 * scale), round(60 * scale)]
    flow.write_mesh(case, pipe_cells, 1, axial_cells, "pipe")
    flow.write_fields(case, reynolds, pipe_cells)
    flow.write_settings(case, reynolds)
    run(case, "blockMesh")
    run(case, "simpleFoam")
    solved = last_folder(case)
    for name in ("U", "k", "epsilon", "nut"):
        shutil.copy(solved / name, case / "0" / name)
    shutil.rmtree(solved)
    write_heat(case, reynolds, prandtl)
    run(case, "buoyantSimpleFoam")
    print("outlet_rise %.5f" % outlet_rise(case, pipe_cells, axial_cells))


if __name__ == "__main__":
    main()
