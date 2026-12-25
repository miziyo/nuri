# 회로 기판 냉각 (buoyantSimpleFoam/circuitBoardCooling)을 벽까지 가는 칸으로 푸는 케이스. circuit_board.sh가 부른다.
# 튜토리얼은 칸이 12.5~20 mm이고 기판에 두께가 없다. 여기서는 기판에 닿은 첫 칸이 약 0.2 mm이고, 기판의 두께 (5 mm, 20 mm)는 Nuri의 형상과 같다.
# 쓰임: python3 -I circuit_board_case.py make <케이스 폴더>            튜토리얼의 케이스 위에 격자와 처음 값을 쓴다
#       python3 -I circuit_board_case.py read <온도 파일> <출력 CSV>   기판마다 두 면의 평균 온도 상승을 적는다
import sys

LENGTHS = [0, 0.3, 0.305, 0.59, 0.61, 1.0]
HEIGHTS = [0, 0.2, 0.5]
ACROSS = [(56, "0.02"), (8, "1"), (72, "((0.5 0.5 50) (0.5 0.5 0.02))"), (16, "1"), (64, "50")]
BOARD_CELLS, BOARD_GROWTH = 64, 30
UPWARD = [(BOARD_CELLS, f"((0.5 0.5 {BOARD_GROWTH}) (0.5 0.5 {1 / BOARD_GROWTH:.6g}))"), (56, "30")]
WALLS = "(floor|ceiling|thin|thick|tops)"


def corner(i, j, layer):
    return (layer * len(HEIGHTS) + j) * len(LENGTHS) + i


def upright(i, j):
    return f"({corner(i, j, 0)} {corner(i, j + 1, 0)} {corner(i, j + 1, 1)} {corner(i, j, 1)})"


def level(i, j):
    return f"({corner(i, j, 0)} {corner(i, j, 1)} {corner(i + 1, j, 1)} {corner(i + 1, j, 0)})"


def write_mesh(case):
    patches = {
        "inlet": ("patch", [upright(0, 0), upright(0, 1)]),
        "outlet": ("patch", [upright(5, 0), upright(5, 1)]),
        "floor": ("wall", [level(0, 0), level(2, 0), level(4, 0)]),
        "ceiling": ("wall", [level(i, 2) for i in range(5)]),
        "thin": ("wall", [upright(1, 0), upright(2, 0)]),
        "thick": ("wall", [upright(3, 0), upright(4, 0)]),
        "tops": ("wall", [level(1, 1), level(3, 1)]),
    }
    with open(f"{case}/system/blockMeshDict", "w") as file:
        file.write(header("dictionary", "blockMeshDict") + "scale 1;\nvertices\n(\n")
        file.writelines(f"({x} {y} {z})\n" for z in (0, 0.1) for y in HEIGHTS for x in LENGTHS)
        file.write(");\nblocks\n(\n")
        for j, (rows, up) in enumerate(UPWARD):
            for i, (columns, along) in enumerate(ACROSS):
                if j == 0 and i in (1, 3):
                    continue
                ring = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
                numbers = " ".join(str(corner(*place, layer)) for layer in (0, 1) for place in ring)
                file.write(f"hex ({numbers}) ({columns} {rows} 1) simpleGrading ({along} {up} 1)\n")
        file.write(");\nedges ();\nboundary\n(\n")
        file.writelines(f"{name} {{ type {kind}; faces ({' '.join(faces)}); }}\n" for name, (kind, faces) in patches.items())
        file.write(");\ndefaultPatch { name sides; type empty; }\n")


def header(kind, name):
    return f"FoamFile {{ version 2.0; format ascii; class {kind}; object {name}; }}\n"


def write_field(case, name, units, start, conditions, kind="volScalarField"):
    with open(f"{case}/0/{name}", "w") as file:
        file.write(header(kind, name) + f"dimensions [{units}];\ninternalField uniform {start};\nboundaryField\n{{\nsides {{ type empty; }}\n")
        file.writelines(f"{patch} {{ {text} }}\n" for patch, text in conditions.items())
        file.write("}\n")


def fixed(value):
    return f"type fixedValue; value uniform {value};"


def leaving(value, inlet_value=None):
    return f"type inletOutlet; inletValue uniform {inlet_value or value}; value uniform {value};"


def heated(flux):
    return f"type externalWallHeatFluxTemperature; mode flux; q uniform {flux}; kappaMethod fluidThermo; value uniform 300;"


def write_fields(case):
    walls = f'"{WALLS}"'
    computed = "type calculated; value uniform 0;"
    write_field(case, "U", "0 1 -1 0 0 0 0", "(0.1 0 0)", {"inlet": fixed("(0.1 0 0)"), "outlet": leaving("(0.1 0 0)", "(0 0 0)"), walls: "type noSlip;"}, "volVectorField")
    # 뒤에 적은 이름이 앞의 묶음보다 먼저 쓰인다.
    write_field(case, "T", "0 0 0 1 0 0 0", 300, {"inlet": fixed(300), "outlet": leaving(300), walls: "type zeroGradient;", "thin": heated(50), "thick": heated(170)})
    write_field(case, "k", "0 2 -2 0 0 0 0", 0.1, {"inlet": fixed(0.1), "outlet": leaving(0.1), walls: fixed(1e-10)})
    # 튜토리얼의 k = 0.1, ε = 0.01에서 ω = ε/(0.09 k)
    write_field(case, "omega", "0 0 -1 0 0 0 0", 1.1111, {"inlet": fixed(1.1111), "outlet": leaving(1.1111), walls: "type omegaWallFunction; value uniform 1.1111;"})
    write_field(case, "nut", "0 2 -1 0 0 0 0", 0, {"inlet": computed, "outlet": computed, walls: "type nutLowReWallFunction; value uniform 0;"})
    write_field(case, "alphat", "1 -1 -1 0 0 0 0", 0, {"inlet": computed, "outlet": computed, walls: "type compressible::alphatWallFunction; Prt 0.85; value uniform 0;"})
    write_field(case, "p", "1 -1 -2 0 0 0 0", 101325, {f'"(inlet|outlet|{WALLS[1:-1]})"': "type calculated; value uniform 101325;"})
    write_field(case, "p_rgh", "1 -1 -2 0 0 0 0", 101325,
                {"outlet": fixed(101325), f'"(inlet|{WALLS[1:-1]})"': "type fixedFluxPressure; gradient uniform 0; value uniform 101325;"})


def read_rises(path, output):
    with open(path) as file:
        text = file.read()
    text = text[text.index("boundaryField"):]
    half = [BOARD_GROWTH ** (row / (BOARD_CELLS // 2 - 1)) for row in range(BOARD_CELLS // 2)]
    sizes = (half + half[::-1]) * 2
    rises = []
    for name in ("thin", "thick"):
        block = text[text.index(f"    {name}\n"):]
        block = block[block.index("value  "):]
        values = [float(value) for value in block[block.index("(") + 1:block.index(")")].split()]
        if len(values) != len(sizes):
            raise ValueError(f"board {name} has {len(values)} faces, expected {len(sizes)}")
        rises.append(sum(size * value for size, value in zip(sizes, values)) / sum(sizes) - 300)
    with open(output, "w") as file:
        file.write("thin,thick\n" + ",".join(f"{rise:.4g}" for rise in rises) + "\n")


if sys.argv[1] == "make":
    write_mesh(sys.argv[2])
    write_fields(sys.argv[2])
else:
    read_rises(sys.argv[2], sys.argv[3])
