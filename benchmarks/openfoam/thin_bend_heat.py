"""180° 꺾인 2D 관 (examples/openfoam_tutorials/thin_bend.toml)의 벽에서 유체로 가는 열을 OpenFOAM rhoSimpleFoam realizableKE로 푼다.

형상과 흐름의 조건은 OpenFOAM 튜토리얼 simpleFoam squareBend를 가운데에서 자른 것이다 (폭 50 mm, 10 m/s, 점성 1.5e-5 m²/s).
벽은 모두 310 K, 들어오는 공기는 300 K, Prandtl 수는 0.7이다. 난류 Prandtl 수는 0.85, 벽은 alphatJayatillekeWallFunction이다.
먼저 simpleFoam으로 흐름을 풀고, 그 흐름에서 시작해 온도를 함께 푼다.
쓰임: python3 thin_bend_heat.py <작업 폴더> <폭을 나누는 칸 수> <simpleFoam 반복 수> [벽 옆 칸을 다른 칸의 몇 배로 두껍게 둘지, 기본 1]
벽 법칙은 벽 옆 칸이 로그 층에 있을 때 맞다. 폭 80칸이면 벽 옆 칸의 y+가 6~20이라 그보다 가늘다. 두께를 2배로 두면 40칸과 같은 자리를 읽는다.
결과: 꺾인 안쪽 벽과 모든 벽에서 유체로 가는 열 / (밀도 x 비열 x 10 K x 폭 x 10 m/s)

Ubuntu 24.04의 openfoam 1912 (apt)로 푼다: WM_PROJECT_DIR=/usr/share/openfoam.
"""
import math
import pathlib
import re
import shutil
import sys

from turbulent_pipe_heat import SPECIFIC_HEAT, last_folder, run
from turbulent_pipe_tank import write

VISCOSITY, PRANDTL = 1.5e-5, 0.7
SPEED, WIDTH = 10.0, 0.05
HEAT_ITERATIONS = 4000
WALLS = ("innerWalls", "walls")
# 앞면의 꼭짓점 (mm)과 원호의 가운데 점. 뒷면은 번호에 10을 더한다.
POINTS = [(-50, 25), (0, 25), (-50, 75), (0, 75), (-500, -75), (0, -75), (-500, -25), (0, -25), (25, 0), (75, 0)]
INNER_ARCS = [(1, 8, 17.678, 17.678), (7, 8, 17.678, -17.678)]
OUTER_ARCS = [(3, 9, 53.033, 53.033), (5, 9, 53.033, -53.033)]


def write_mesh(case, cells, wall_layers):
    vertices = "".join(f"({x} {y} {z})" for z in (0.5, -0.5) for x, y in POINTS)
    # 칸은 입구와 꺾인 곳에서 거의 정사각형이고, 출구 쪽 관은 흐름 방향으로 폭의 1/80씩 나눈 튜토리얼의 비율을 따른다.
    share = wall_layers / cells
    across, grading = cells - 2 * wall_layers + 2, f"(({share} 1 1) ({1 - 2 * share} {cells - 2 * wall_layers} 1) ({share} 1 1))"
    blocks = "".join(f"hex ({a} {b} {b + 10} {a + 10} {c} {d} {d + 10} {c + 10}) ({count} 1 {across}) simpleGrading (1 1 {grading})"
                     for a, b, c, d, count in ((0, 1, 2, 3, cells), (4, 5, 6, 7, 10 * cells), (1, 8, 3, 9, 3 * cells // 2), (5, 9, 7, 8, 3 * cells // 2)))
    edges = "".join(f"arc {a + side} {b + side} ({x} {y} {z})" for side, z in ((0, 0.5), (10, -0.5)) for a, b, x, y in INNER_ARCS + OUTER_ARCS)
    flat = "".join(f"({a + side} {b + side} {c + side} {d + side})" for side in (0, 10) for a, b, c, d in ((0, 1, 3, 2), (4, 5, 7, 6), (1, 8, 9, 3), (5, 9, 8, 7)))
    inner = "".join(f"({a} {b} {b + 10} {a + 10})" for a, b, _, _ in INNER_ARCS)
    write(case / "system/blockMeshDict", "dictionary", f"scale 0.001;vertices ({vertices});blocks ({blocks});edges ({edges});"
          f"boundary (inlet{{type patch;faces ((0 2 12 10));}} outlet{{type patch;faces ((4 6 16 14));}} frontAndBack{{type empty;faces ({flat});}}"
          f"innerWalls{{type wall;faces ({inner});}});defaultPatch{{name walls;type wall;}}")


def write_field(case, name, kind, dimensions, start, inlet, outlet, walls):
    sides = " ".join(f"{wall}{{{walls}}}" for wall in WALLS)
    write(case / "0" / name, kind, f"dimensions {dimensions};internalField {start if 'uniform' in start else 'uniform ' + start};"
          f"boundaryField{{inlet{{{inlet}}} outlet{{{outlet}}} {sides} frontAndBack{{type empty;}}}}")


def write_flow(case, iterations):
    back = "type inletOutlet;inletValue uniform %s;value uniform %s;"
    write_field(case, "U", "volVectorField", "[0 1 -1 0 0 0 0]", "(0 0 0)", f"type fixedValue;value uniform ({SPEED} 0 0);", back % ("(0 0 0)", "(0 0 0)"), "type noSlip;")
    write_field(case, "p", "volScalarField", "[0 2 -2 0 0 0 0]", "0", "type zeroGradient;", "type fixedValue;value uniform 0;", "type zeroGradient;")
    write_field(case, "k", "volScalarField", "[0 2 -2 0 0 0 0]", "1", "type turbulentIntensityKineticEnergyInlet;intensity 0.05;value uniform 1;",
                back % (1, 1), "type kqRWallFunction;value uniform 1;")
    write_field(case, "epsilon", "volScalarField", "[0 2 -3 0 0 0 0]", "200", "type turbulentMixingLengthDissipationRateInlet;mixingLength 0.005;value uniform 200;",
                back % (200, 200), "type epsilonWallFunction;value uniform 200;")
    write_field(case, "nut", "volScalarField", "[0 2 -1 0 0 0 0]", "0", "type calculated;value uniform 0;", "type calculated;value uniform 0;", "type nutkWallFunction;value uniform 0;")
    write(case / "constant/transportProperties", "dictionary", f"transportModel Newtonian;nu {VISCOSITY};")
    write(case / "constant/turbulenceProperties", "dictionary", "simulationType RAS;RAS{RASModel realizableKE;turbulence on;printCoeffs on;}")
    write_control(case, "simpleFoam", iterations)
    write(case / "system/fvSchemes", "dictionary", """ddtSchemes{default steadyState;} gradSchemes{default Gauss linear;}
divSchemes{default none;div(phi,U) bounded Gauss limitedLinearV 1;div(phi,k) bounded Gauss limitedLinear 1;div(phi,epsilon) bounded Gauss limitedLinear 1;
div(phi,h) bounded Gauss limitedLinear 1;div(phi,K) bounded Gauss limitedLinear 1;div((nuEff*dev2(T(grad(U))))) Gauss linear;div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;}
laplacianSchemes{default Gauss linear corrected;} interpolationSchemes{default linear;} snGradSchemes{default corrected;} wallDist{method meshWave;}""")
    write(case / "system/fvSolution", "dictionary", """solvers{p{solver GAMG;smoother GaussSeidel;tolerance 1e-7;relTol 0.01;}
"(U|k|epsilon)"{solver smoothSolver;smoother GaussSeidel;tolerance 1e-8;relTol 0.1;}}
SIMPLE{nNonOrthogonalCorrectors 0;consistent yes;} relaxationFactors{equations{U 0.9;".*" 0.7;}}""")


def write_control(case, program, iterations):
    write(case / "system/controlDict", "dictionary", f"application {program};startFrom startTime;startTime 0;stopAt endTime;endTime {iterations};"
          f"deltaT 1;writeControl timeStep;writeInterval {iterations};writePrecision 8;")


def solved_pressure(folder):
    """simpleFoam의 압력 (p/ρ)을 rhoSimpleFoam의 압력 (Pa, 출구 1e5)으로 바꾼 목록"""
    listed = re.search(r"internalField\s+nonuniform[^\n]*\n\d+\n\(\n(.*?)\n\)", (folder / "p").read_text(), re.S).group(1).split()
    return f"nonuniform List<scalar> {len(listed)}({' '.join('%.8g' % (1e5 + float(value)) for value in listed)})"


def write_heat(case, start):
    calculated = "type calculated;value uniform %s;"
    write_field(case, "p", "volScalarField", "[1 -1 -2 0 0 0 0]", start, "type zeroGradient;", "type fixedValue;value uniform 1e5;", "type zeroGradient;")
    write_field(case, "T", "volScalarField", "[0 0 0 1 0 0 0]", "300", "type fixedValue;value uniform 300;",
                "type inletOutlet;inletValue uniform 300;value uniform 300;", "type fixedValue;value uniform 310;")
    write_field(case, "alphat", "volScalarField", "[1 -1 -1 0 0 0 0]", "0", calculated % 0, calculated % 0,
                "type compressible::alphatJayatillekeWallFunction;Prt 0.85;value uniform 0;")
    write(case / "constant/thermophysicalProperties", "dictionary", f"""thermoType{{type heRhoThermo;mixture pureMixture;transport const;
thermo hConst;equationOfState rhoConst;specie specie;energy sensibleEnthalpy;}}
mixture{{specie{{molWeight 18;}} equationOfState{{rho 1;}} thermodynamics{{Cp {SPECIFIC_HEAT};Hf 0;}} transport{{mu {VISCOSITY};Pr {PRANDTL};}}}}""")
    write_control(case, "rhoSimpleFoam", HEAT_ITERATIONS)
    write(case / "system/fvSolution", "dictionary", """solvers{p{solver GAMG;smoother GaussSeidel;tolerance 1e-8;relTol 0.01;}
"(U|h|k|epsilon)"{solver smoothSolver;smoother symGaussSeidel;tolerance 1e-10;relTol 0.1;}}
SIMPLE{consistent yes;nNonOrthogonalCorrectors 0;pMin 1e4;pMax 1e6;}
relaxationFactors{fields{rho 1;} equations{U 0.9;h 0.98;".*" 0.7;}}""")


def content(path):
    text = path.read_text()
    return text[text.index("}") + 1:]


def integers(path):
    text = content(path)
    return [int(value) for value in text[text.index("(") + 1:text.rindex(")")].split()]


def patch_values(path, patch):
    """경계의 면마다의 값 (`value nonuniform`)"""
    block = re.search(r"\n    " + patch + r"\s*\{(.*?)\n    \}", content(path), re.S).group(1)
    return [float(value) for value in re.search(r"\bvalue\s+nonuniform[^(]*\((.*?)\)", block, re.S).group(1).split()]


def wall_heat(case):
    """벽마다 유체로 가는 열 (W). 벽 옆 칸의 온도와 벽 법칙이 정한 alphat으로 면마다 구한다."""
    mesh, result = case / "constant/polyMesh", last_folder(case)
    points = [tuple(map(float, row.split())) for row in re.findall(r"\(([^()]+)\)", content(mesh / "points"))]
    faces = [[points[int(number)] for number in row.split()] for row in re.findall(r"\d+\(([^()]+)\)", content(mesh / "faces"))]
    patches = {name: (int(count), int(start)) for name, count, start in
               re.findall(r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", content(mesh / "boundary"))}
    owner, neighbour = integers(mesh / "owner"), integers(mesh / "neighbour")
    corners = {}
    for number, face in enumerate(faces):
        for cell in [owner[number]] + neighbour[number:number + 1]:
            corners.setdefault(cell, set()).update(face)
    temperature = [float(value) for value in re.search(r"internalField[^(]*\((.*?)\)", content(result / "T"), re.S).group(1).split()]

    def middle(places):
        return [sum(column) / len(places) for column in zip(*places)]

    heat = {}
    for name in WALLS:
        count, start = patches[name]
        heat[name] = 0.0
        for face, cell, mixing in zip(faces[start:start + count], owner[start:start + count], patch_values(result / "alphat", name)):
            (x, y, _), (cell_x, cell_y, _) = middle(face), middle(corners[cell])
            (x1, y1), (x2, y2) = {point[:2] for point in face}
            length = math.hypot(x2 - x1, y2 - y1)
            depth = max(point[2] for point in face) - min(point[2] for point in face)
            distance = abs((x2 - x1) * (cell_y - y) - (y2 - y1) * (cell_x - x)) / length
            heat[name] += SPECIFIC_HEAT * (VISCOSITY / PRANDTL + mixing) * (310 - temperature[cell]) / distance * length * depth
    leaving = zip(patch_values(result / "phi", "outlet"), patch_values(result / "T", "outlet"))
    return heat, sum(SPECIFIC_HEAT * flux * (value - 300) for flux, value in leaving)


def main():
    case, cells, iterations = pathlib.Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
    write_mesh(case, cells, int(sys.argv[4]) if len(sys.argv) > 4 else 1)
    write_flow(case, iterations)
    run(case, "blockMesh")
    run(case, "simpleFoam")
    solved = last_folder(case)
    for name in ("U", "k", "epsilon", "nut"):
        shutil.copy(solved / name, case / "0" / name)
    solved.rename(case / "flow")
    write_heat(case, solved_pressure(case / "flow"))
    run(case, "rhoSimpleFoam")
    heat, gained = wall_heat(case)
    scale = SPECIFIC_HEAT * 10 * SPEED * WIDTH * 1e-3
    print("cells %d inner %.6f all %.6f outlet %.6f" % (cells, heat["innerWalls"] / scale, sum(heat.values()) / scale, gained / scale))


if __name__ == "__main__":
    main()
