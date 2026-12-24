"""두꺼운 벽을 가진 관의 난류와 고체의 열전도를 OpenFOAM chtMultiRegionSimpleFoam realizableKE로 함께 푼다. 축대칭 5° 쐐기 격자.

형상과 온도 조건은 thick_pipe.sh와 같다: 안지름 D = 10 mm, 바깥지름 1.6 D, 길이 4 D, 유입 300 K, 바깥 면 301 K, 앞뒤에 0.3 D씩 단열 벽.
유입은 발달한 난류 (turbulent_pipe_tank.py와 같은 식), 평균 속도 1 m/s. 난류 Prandtl 수 0.85.
닿는 벽은 alphatJayatillekeWallFunction과 turbulentTemperatureCoupledBaffleMixed다. 중력과 부력은 없다.
쓰임: python3 turbulent_thick_pipe.py <작업 폴더> <레이놀즈 수> <Prandtl 수> <고체/유체 열전도율 비> [칸 크기 mm, 기본 0.125]
결과: 출구의 섞인 온도와 안쪽 벽의 평균 온도 (유입 0, 바깥 면 1로 나눈 값). 벽 온도는 벽 면의 값이다.

Ubuntu 24.04의 openfoam 1912 (apt)로 푼다: WM_PROJECT_DIR=/usr/share/openfoam.
"""
import math
import os
import pathlib
import re
import subprocess
import sys

import turbulent_pipe_tank as flow

DIAMETER, VELOCITY, SPECIFIC_HEAT = 0.01, 1.0, 1e6
ITERATIONS = 4000
SHARED = '"(back|front)"{type wedge;} axis{type empty;}'


def write_fluid(case, reynolds, prandtl, ratio, rings):
    viscosity = VELOCITY * DIAMETER / reynolds
    conductivity = viscosity * SPECIFIC_HEAT / prandtl
    for region, kind, energy in (("fluid", "heRhoThermo", f"transport{{mu {viscosity};Pr {prandtl};}}"), ("solid", "heSolidThermo", f"transport{{kappa {ratio * conductivity};}}")):
        transport = "const" if region == "fluid" else "constIso"
        flow.write(case / f"constant/{region}/thermophysicalProperties", "dictionary", f"""thermoType{{type {kind};mixture pureMixture;transport {transport};
thermo hConst;equationOfState rhoConst;specie specie;energy sensibleEnthalpy;}}
mixture{{specie{{molWeight 18;}} equationOfState{{rho 1;}} thermodynamics{{Cp {SPECIFIC_HEAT};Hf 0;}} {energy}}}""")
    flow.write(case / "constant/fluid/turbulenceProperties", "dictionary", "simulationType RAS;RAS{RASModel realizableKE;turbulence on;printCoeffs off;}")

    # 유입의 속도, k, ε: 벽 법칙과 발달한 관의 모양 (길이는 D, 속도는 U로 나눈 값)
    friction = math.sqrt(flow.smooth_pipe_friction(reynolds) / 8)
    radii = [(ring + 0.5) / rings / 2 for ring in range(rings)]
    speeds = [flow.wall_law((0.5 - r) * friction * reynolds) for r in radii]
    mean = sum(u * r for u, r in zip(speeds, radii)) / sum(radii)
    distances = [0.5 - r for r in radii]
    energies = [friction**2 / 0.3 * (0.28 + 0.72 * (1 - 2 * d) ** 2) * VELOCITY**2 for d in distances]
    dissipations = [friction**3 / (flow.KARMAN * d) * (0.5 + 0.5 * (1 - 4 * d * d) ** 3) * VELOCITY**3 / DIAMETER for d in distances]

    def field(name, kind, dimensions, start, inlet, outlet, walls):
        flow.write(case / "0/fluid" / name, kind, f"dimensions {dimensions};internalField uniform {start};"
                   f'boundaryField{{inlet{{{inlet}}} outlet{{{outlet}}} "(fluid_to_solid|sleeve)"{{{walls}}} {SHARED}}}')

    def listing(kind, values):
        return f"type fixedValue;value nonuniform List<{kind}> {len(values)}({' '.join(values)});"

    free, calculated = "type zeroGradient;", "type calculated;value uniform 0;"
    field("U", "volVectorField", "[0 1 -1 0 0 0 0]", f"({VELOCITY} 0 0)",
          listing("vector", ["(%.10g 0 0)" % (VELOCITY * u / mean) for u in speeds]), free, "type noSlip;")
    field("k", "volScalarField", "[0 2 -2 0 0 0 0]", energies[rings // 2], listing("scalar", ["%.10g" % v for v in energies]), free,
          f"type kqRWallFunction;value uniform {energies[-1]};")
    field("epsilon", "volScalarField", "[0 2 -3 0 0 0 0]", dissipations[rings // 2], listing("scalar", ["%.10g" % v for v in dissipations]), free,
          f"type epsilonWallFunction;value uniform {dissipations[-1]};")
    field("nut", "volScalarField", "[0 2 -1 0 0 0 0]", 0, calculated, calculated, "type nutUWallFunction;value uniform 0;")
    field("alphat", "volScalarField", "[1 -1 -1 0 0 0 0]", 0, calculated, calculated,
          "type compressible::alphatJayatillekeWallFunction;Prt 0.85;value uniform 0;")


def write_settings(case):
    control = case / "system/controlDict"
    control.write_text(control.read_text().replace("1500;", f"{ITERATIONS};"))
    schemes = case / "system/fluid/fvSchemes"
    text = schemes.read_text()
    schemes.write_text(text.replace("div(phi,U) Gauss linear;", "div(phi,U) bounded Gauss linearUpwind grad(U);")
                       .replace("div(phi,h) Gauss linear;", "div(phi,h) bounded Gauss limitedLinear 1;div(phi,k) bounded Gauss limitedLinear 1;"
                                "div(phi,epsilon) bounded Gauss limitedLinear 1;") + "wallDist{method meshWave;}\n")
    solution = case / "system/fluid/fvSolution"
    text = solution.read_text()
    solution.write_text(text.replace('"(U|h)"', '"(U|h|k|epsilon)"').replace("U 0.7; h 1;", "U 0.7; h 0.95; k 0.7; epsilon 0.7;")
                        .replace("tolerance 1e-14; relTol 0.001", "tolerance 1e-12; relTol 0.05"))


def values(path):
    listed = re.search(r"internalField\s+nonuniform[^\n]*\n\d+\n\(\n(.*?)\n\)", path.read_text(), re.S).group(1)
    return [float(line.strip("()").split()[0]) for line in listed.split("\n")]


def wall_values(path):
    block = re.search(r"fluid_to_solid\s*\{(.*?)\n    \}", path.read_text(), re.S).group(1)
    listed = re.search(r"\bvalue\s+nonuniform[^\n]*\n\d+\n\(\n(.*?)\n\)", block, re.S).group(1)
    return [float(line) for line in listed.split("\n")]


def main():
    case, reynolds, prandtl, ratio = pathlib.Path(sys.argv[1]), *map(float, sys.argv[2:5])
    size = float(sys.argv[5]) if len(sys.argv) > 5 else 0.125
    tools = pathlib.Path(__file__).parent
    subprocess.run(["bash", tools / "thick_pipe.sh", case, "1", "1", str(size)], check=True, env={**os.environ, "PREPARE_ONLY": "1"})
    # thick_pipe.sh와 같은 반올림 (절반은 올림)
    rings, along, sleeve = (int(length / size + 0.5) for length in (5, 40, 3))
    write_fluid(case, reynolds, prandtl, ratio, rings)
    write_settings(case)
    for command in (["blockMesh"], ["splitMeshRegions", "-cellZones", "-overwrite"], ["chtMultiRegionSimpleFoam"]):
        with open(case / f"log.{command[0]}", "w") as log:
            subprocess.run(command, cwd=case, stdout=log, stderr=subprocess.STDOUT, check=True)
    folder = max((p for p in case.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))
    temperature, velocity = values(folder / "fluid/T"), values(folder / "fluid/U")
    # 유체 칸은 앞 단열 구간, 고체가 두른 구간, 뒤 단열 구간의 순서다. 마지막 열이 출구다.
    first = (sleeve + along) * rings
    outlet = [first + (ring + 1) * sleeve - 1 for ring in range(rings)]
    weights = [(ring + 0.5) * velocity[cell] for ring, cell in enumerate(outlet)]
    mixed = sum(w * temperature[cell] for w, cell in zip(weights, outlet)) / sum(weights)
    wall = wall_values(folder / "fluid/T")
    print("time %s outlet %.5f wall %.5f" % (folder.name, mixed - 300, sum(wall) / len(wall) - 300))


if __name__ == "__main__":
    main()
