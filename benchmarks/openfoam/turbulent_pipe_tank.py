"""관-통-관 (examples/step/pipe_tank.step)의 난류를 OpenFOAM simpleFoam realizableKE로 푼다. 축대칭이라 5° 쐐기 격자를 쓴다.

길이의 단위는 관 지름 D, 속도의 단위는 관의 평균 속도 U다. 관: 길이 10 D. 통: x = 3..7 D, 지름 4 D.
유입: 발달한 난류 (Reichardt 속도 모양, k와 ε은 internal_turbulence.jl의 inlet_turbulence와 같은 식). 유출: 압력 0.
쓰임: python3 turbulent_pipe_tank.py <작업 폴더> <레이놀즈 수> [격자 배율, 기본 1 (관 지름에 80칸)] [모양: tank 또는 pipe]
모양이 pipe이면 통이 없는 곧은 관이다. 레이놀즈 수가 2300보다 작으면 층류로 푼다 (32/Re와 비교해 설치본을 확인한다).
결과: 유입 면의 평균 압력 / (ρ U²)과 축 위의 압력을 표준 출력에 쓴다.

Ubuntu 24.04의 openfoam 1912 (apt)로 푼다: WM_PROJECT_DIR=/usr/share/openfoam.
conda-forge의 openfoam 2412는 쓰지 않는다. 그 simpleFoam과 pisoFoam은 층류 관의 압력 기울기를 이론보다 25 % 크게 낸다 (같은 격자의 icoFoam은 0.4 %).
"""
import math
import pathlib
import re
import subprocess
import sys

STATIONS = [0, 3, 7, 10]
PIPE_RADIUS, TANK_RADIUS = 0.5, 2.0
KARMAN, WALL_CONSTANT = 0.41, 5.2


def wall_law(y_plus):
    offset = WALL_CONSTANT - math.log(KARMAN) / KARMAN
    return math.log(1 + KARMAN * y_plus) / KARMAN + offset * (1 - math.exp(-y_plus / 11) - y_plus / 11 * math.exp(-y_plus / 3))


def smooth_pipe_friction(reynolds):
    factor = 0.02
    for _ in range(50):
        factor = 1 / (2 * math.log10(reynolds * math.sqrt(factor)) - 0.8) ** 2
    return factor


def write(path, kind, body):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"FoamFile{{version 2.0;format ascii;class {kind};object {path.name};}}\n{body}\n")


def write_mesh(case, pipe_cells, tank_cells, axial_cells, shape):
    half_angle = math.radians(2.5)
    points = []

    def point(x, radius, side):
        points.append((x, radius * math.cos(half_angle), side * radius * math.sin(half_angle)))
        return len(points) - 1

    axis = [point(x, 0, 1) for x in STATIONS]
    back = [point(x, PIPE_RADIUS, -1) for x in STATIONS]
    front = [point(x, PIPE_RADIUS, 1) for x in STATIONS]
    tank_back = {i: point(STATIONS[i], TANK_RADIUS, -1) for i in (1, 2)}
    tank_front = {i: point(STATIONS[i], TANK_RADIUS, 1) for i in (1, 2)}
    blocks = "".join(
        f"hex ({axis[i]} {axis[i+1]} {back[i+1]} {back[i]} {axis[i]} {axis[i+1]} {front[i+1]} {front[i]}) "
        f"({axial_cells[i]} {pipe_cells} 1) simpleGrading (1 1 1)\n" for i in range(3))
    if shape == "tank":
        blocks += (f"hex ({back[1]} {back[2]} {tank_back[2]} {tank_back[1]} {front[1]} {front[2]} {tank_front[2]} {tank_front[1]}) "
                   f"({axial_cells[1]} {tank_cells} 1) simpleGrading (1 1 1)\n")

    def wedge(ring, tank):
        core = "".join(f"({axis[i]} {axis[i+1]} {ring[i+1]} {ring[i]})" for i in range(3))
        return core + (f"({ring[1]} {ring[2]} {tank[2]} {tank[1]})" if shape == "tank" else "")

    walls = (f"({back[0]} {back[1]} {front[1]} {front[0]})({back[2]} {back[3]} {front[3]} {front[2]})"
             f"({tank_back[1]} {tank_back[2]} {tank_front[2]} {tank_front[1]})({back[1]} {tank_back[1]} {tank_front[1]} {front[1]})"
             f"({back[2]} {tank_back[2]} {tank_front[2]} {front[2]})")
    if shape == "pipe":
        walls = "".join(f"({back[i]} {back[i+1]} {front[i+1]} {front[i]})" for i in range(3))
        del points[12:]
    listed = "\n".join("(%.12g %.12g %.12g)" % p for p in points)
    write(case / "system/blockMeshDict", "dictionary", f"""scale 1;
vertices ({listed});
blocks ({blocks});
edges ();
boundary (
inlet{{type patch;faces (({axis[0]} {back[0]} {front[0]} {axis[0]}));}}
outlet{{type patch;faces (({axis[3]} {back[3]} {front[3]} {axis[3]}));}}
walls{{type wall;faces ({walls});}}
back{{type wedge;faces ({wedge(back, tank_back)});}}
front{{type wedge;faces ({wedge(front, tank_front)});}}
);""")


def write_fields(case, reynolds, pipe_cells):
    friction = math.sqrt(smooth_pipe_friction(reynolds) / 8)
    radii = [(j + 0.5) / pipe_cells * PIPE_RADIUS for j in range(pipe_cells)]
    speeds = [wall_law((PIPE_RADIUS - r) * friction * reynolds) for r in radii]
    mean = sum(u * r for u, r in zip(speeds, radii)) / sum(radii)
    energies, dissipations = [], []
    for r in radii:
        distance = PIPE_RADIUS - r
        x = distance / PIPE_RADIUS
        energies.append(friction**2 / 0.3 * (0.28 + 0.72 * (1 - x) ** 2))
        dissipations.append(friction**3 / (KARMAN * distance) * (0.5 + 0.5 * (1 - x * x) ** 3))

    def listing(kind, values):
        return f"nonuniform List<{kind}> {len(values)}({' '.join(values)})"

    def field(name, kind, dimensions, start, boundary):
        write(case / "0" / name, kind, f"dimensions {dimensions};internalField uniform {start};"
              f"boundaryField{{{boundary} back{{type wedge;}} front{{type wedge;}}}}")

    field("U", "volVectorField", "[0 1 -1 0 0 0 0]", "(0.1 0 0)",
          f"inlet{{type fixedValue;value {listing('vector', ['(%.8g 0 0)' % (u / mean) for u in speeds])};}}"
          "outlet{type inletOutlet;inletValue uniform (0 0 0);value uniform (0 0 0);} walls{type noSlip;}")
    field("p", "volScalarField", "[0 2 -2 0 0 0 0]", "0",
          "inlet{type zeroGradient;} outlet{type fixedValue;value uniform 0;} walls{type zeroGradient;}")
    field("k", "volScalarField", "[0 2 -2 0 0 0 0]", "0.005",
          f"inlet{{type fixedValue;value {listing('scalar', ['%.8g' % v for v in energies])};}}"
          "outlet{type zeroGradient;} walls{type kqRWallFunction;value uniform 0.005;}")
    field("epsilon", "volScalarField", "[0 2 -3 0 0 0 0]", "0.002",
          f"inlet{{type fixedValue;value {listing('scalar', ['%.8g' % v for v in dissipations])};}}"
          "outlet{type zeroGradient;} walls{type epsilonWallFunction;value uniform 0.002;}")
    field("nut", "volScalarField", "[0 2 -1 0 0 0 0]", "0.001",
          "inlet{type calculated;value uniform 0;} outlet{type calculated;value uniform 0;} walls{type nutUWallFunction;value uniform 0;}")


def write_settings(case, reynolds):
    write(case / "constant/transportProperties", "dictionary", f"transportModel Newtonian;nu {1 / reynolds};")
    write(case / "constant/turbulenceProperties", "dictionary",
          "simulationType RAS;RAS{RASModel realizableKE;turbulence on;printCoeffs on;}" if reynolds > 2300 else "simulationType laminar;")
    write(case / "system/controlDict", "dictionary", """application simpleFoam;startFrom startTime;startTime 0;stopAt endTime;endTime 6000;
deltaT 1;writeControl timeStep;writeInterval 1000;purgeWrite 1;""")
    write(case / "system/fvSchemes", "dictionary", """ddtSchemes{default steadyState;} gradSchemes{default Gauss linear;}
divSchemes{default none;div(phi,U) bounded Gauss linearUpwind grad(U);div(phi,k) bounded Gauss limitedLinear 1;
div(phi,epsilon) bounded Gauss limitedLinear 1;div((nuEff*dev2(T(grad(U))))) Gauss linear;}
laplacianSchemes{default Gauss linear corrected;} interpolationSchemes{default linear;} snGradSchemes{default corrected;}
wallDist{method meshWave;}""")
    write(case / "system/fvSolution", "dictionary", """solvers{p{solver GAMG;smoother GaussSeidel;tolerance 1e-9;relTol 0.05;}
"(U|k|epsilon)"{solver smoothSolver;smoother symGaussSeidel;tolerance 1e-10;relTol 0.1;}}
SIMPLE{consistent yes;nNonOrthogonalCorrectors 0;residualControl{p 1e-5;U 1e-6;"(k|epsilon)" 1e-6;}}
relaxationFactors{equations{U 0.8;".*" 0.7;}}""")


def pressures(case, pipe_cells, axial_cells):
    """유입 면의 평균 압력 (첫 두 칸에서 늘림)과 축 위의 (x, 압력) 목록"""
    last = max((p for p in case.iterdir() if p.name.isdigit() and p.name != "0"), key=lambda p: int(p.name))
    text = (last / "p").read_text()
    values = [float(v) for v in re.search(r"internalField[^(]*\(([^)]*)\)", text).group(1).split()]
    line, start = [], 0
    for i, count in enumerate(axial_cells):
        width = (STATIONS[i + 1] - STATIONS[i]) / count
        line += [(STATIONS[i] + (n + 0.5) * width, values[start + n]) for n in range(count)]
        start += count * pipe_cells
    count, area = axial_cells[0], sum(ring + 0.5 for ring in range(pipe_cells))
    first, second = (sum((ring + 0.5) * values[ring * count + n] for ring in range(pipe_cells)) / area for n in (0, 1))
    return 1.5 * first - 0.5 * second, line


def main():
    case, reynolds = pathlib.Path(sys.argv[1]), float(sys.argv[2])
    scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    shape = sys.argv[4] if len(sys.argv) > 4 else "tank"
    pipe_cells, tank_cells = round(40 * scale), round(120 * scale)
    axial_cells = [round(150 * scale), round(200 * scale), round(150 * scale)]
    write_mesh(case, pipe_cells, tank_cells, axial_cells, shape)
    write_fields(case, reynolds, pipe_cells)
    write_settings(case, reynolds)
    for program in ("blockMesh", "simpleFoam"):
        with open(case / f"log.{program}", "w") as log:
            subprocess.run([program], cwd=case, stdout=log, stderr=subprocess.STDOUT, check=True)
    inlet, line = pressures(case, pipe_cells, axial_cells)
    print("inlet_pressure_over_rho_U2 %.4f" % inlet)
    for x in (0.1, 1, 2, 2.9, 3.25, 5, 6.75, 7.1, 7.5, 8, 9):
        print("axis x/D %.2f p %.4f" % (x, min(line, key=lambda entry: abs(entry[0] - x))[1]))


if __name__ == "__main__":
    main()
