# 혼합기 (simpleFoam/mixerVessel2D)의 극좌표 격자. 튜토리얼의 날개와 방해판은 두께가 0이지만, 여기서는 각도로 4도와 2도의 두께를 준다.
# Nuri의 형상 (examples/openfoam_tutorials/shapes/mixer_blades.toml)과 같다. aerodynamic_tutorials.sh가 부른다.
# 쓰임: python3 -I mixer_mesh.py <각도 1도와 반지름 1 mm를 나누는 칸 수> <출력 blockMeshDict>
import math
import sys

# 축, 날개 끝, 도는 영역, 방해판 끝, 통의 반지름 (m)
RADII = [0.02, 0.05, 0.06, 0.07, 0.1]
DEPTHS = [0, 0.001]
ANGLES = [90 * quarter + step for quarter in range(4) for step in (-2, 2, 44, 46)]
SECTORS = len(ANGLES)


def vertex(ring, sector, layer):
    return (layer * len(RADII) + ring) * SECTORS + sector % SECTORS


def place(radius, degrees, layer):
    angle = math.radians(degrees)
    return f"({radius * math.cos(angle):.10g} {radius * math.sin(angle):.10g} {DEPTHS[layer]})"


def side_face(first, second):
    return f"({vertex(*first, 0)} {vertex(*second, 0)} {vertex(*second, 1)} {vertex(*first, 1)})"


def is_solid(ring, sector):
    is_blade = ring == 0 and sector % 4 == 0
    is_baffle = ring == 3 and sector % 4 == 2
    return is_blade or is_baffle or not 0 <= ring < len(RADII) - 1


fineness, output = float(sys.argv[1]), sys.argv[2]
radial_cells = [int(1000 * (outer - inner) * fineness + 0.5) for inner, outer in zip(RADII, RADII[1:])]
angular_cells = [int(degrees * fineness + 0.5) for degrees in (4, 42, 2, 42)]
blocks, arcs = [], []
patches = {"rotor": [], "stator": [], "back": [], "front": []}
for ring in range(len(RADII)):
    for sector in range(SECTORS):
        if not (is_solid(ring, sector) and is_solid(ring - 1, sector)):
            following = ANGLES[sector + 1] if sector + 1 < SECTORS else ANGLES[0] + 360
            for layer in range(2):
                arcs.append(f"arc {vertex(ring, sector, layer)} {vertex(ring, sector + 1, layer)} {place(RADII[ring], (ANGLES[sector] + following) / 2, layer)}")
        if is_solid(ring, sector):
            continue
        corners = [(ring, sector), (ring + 1, sector), (ring + 1, sector + 1), (ring, sector + 1)]
        nodes = " ".join(str(vertex(*corner, layer)) for layer in range(2) for corner in corners)
        zone = "rotor" if ring < 2 else ""
        blocks.append(f"hex ({nodes}) {zone} ({radial_cells[ring]} {angular_cells[sector % 4]} 1) simpleGrading (1 1 1)")
        for layer, name in enumerate(("back", "front")):
            patches[name].append("(" + " ".join(str(vertex(*corner, layer)) for corner in corners) + ")")
        for neighbor, first, second in (((ring - 1, sector), 0, 3), ((ring + 1, sector), 1, 2), ((ring, (sector - 1) % SECTORS), 0, 1), ((ring, (sector + 1) % SECTORS), 3, 2)):
            if is_solid(*neighbor):
                patches["rotor" if ring < 2 else "stator"].append(side_face(corners[first], corners[second]))

vertices = [place(radius, degrees, layer) for layer in range(2) for radius in RADII for degrees in ANGLES]
with open(output, "w") as file:
    file.write("FoamFile\n{ version 2.0; format ascii; class dictionary; object blockMeshDict; }\nscale 1;\n")
    for name, lines in (("vertices", vertices), ("blocks", blocks), ("edges", arcs)):
        file.write(f"{name}\n(\n" + "\n".join(lines) + "\n);\n")
    file.write("boundary\n(\n")
    for name, faces in patches.items():
        file.write(f"{name} {{ type {'wall' if name in ('rotor', 'stator') else 'empty'}; faces (\n" + "\n".join(faces) + "\n); }\n")
    file.write(");\n")
