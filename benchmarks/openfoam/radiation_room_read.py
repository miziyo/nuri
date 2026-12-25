# hotRadiationRoom을 푼 케이스에서 벽마다의 열과 공기의 토막마다의 온도를 읽는다. radiation_room.sh와 radiation_room_fine.sh가 부른다.
# 쓰임: python3 -I radiation_room_read.py <케이스 폴더> <결과의 번호> <출력 CSV의 앞 이름>
# 벽 (1 상자, 2 바닥, 3 천장, 4 옆벽)마다: 내보내는 복사 − 받는 복사 (W), 공기로 가는 대류 열 (W). 한 변 1 × 1 × 0.5 m인 토막마다: 평균 온도 (K), 평균 G (W/m²)
import re, sys
from collections import defaultdict
from itertools import product

case, moment, output = sys.argv[1:]


def content(path):
    text = open(f"{case}/{path}").read()
    return text[text.index("}") + 1:]


def numbers(path):
    text = content(path)
    return [int(value) for value in text[text.index("(") + 1:text.rindex(")")].split()]


points = [tuple(map(float, row.split())) for row in re.findall(r"\(([^()]+)\)", content("constant/polyMesh/points"))]
faces = [[int(value) for value in row.split()] for row in re.findall(r"\d+\(([^()]+)\)", content("constant/polyMesh/faces"))]
owner, neighbour = numbers("constant/polyMesh/owner"), numbers("constant/polyMesh/neighbour")
patches = re.findall(r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", content("constant/polyMesh/boundary"))


def corners(face):
    chosen = [points[number] for number in face]
    return [min(column) for column in zip(*chosen)], [max(column) for column in zip(*chosen)]


# 모든 칸이 축에 나란한 네모다.
lowest, highest = defaultdict(lambda: [1e9] * 3), defaultdict(lambda: [-1e9] * 3)
for number, face in enumerate(faces):
    low, high = corners(face)
    for cell in [owner[number]] + ([neighbour[number]] if number < len(neighbour) else []):
        lowest[cell] = [min(pair) for pair in zip(lowest[cell], low)]
        highest[cell] = [max(pair) for pair in zip(highest[cell], high)]


def values(text, count):
    found = re.search(r"nonuniform List<scalar>\s*\d+\s*\((.*?)\)", text, re.S)
    if found:
        return [float(value) for value in found[1].split()]
    return [float(re.search(r"uniform\s+([-\d.e+]+);", text)[1])] * count


def inside(name):
    text = content(f"{moment}/{name}")
    return values(text[text.index("internalField"):text.index("boundaryField")], len(lowest))


def on_patch(name, patch, count):
    text = content(f"{moment}/{name}")
    block = re.search(r"\n    " + patch + r"\s*\{(.*?)\n    \}", text[text.index("boundaryField"):], re.S)[1]
    return values(block[re.search(r"\n\s*value\s", block).start():], count)


temperature, incident = inside("T"), inside("G")
with open(f"{output}_walls.csv", "w") as file:
    file.write("wall,area_m2,radiation_W,convection_W\n")
    assert [name for name, _, _ in patches] == ["box", "floor", "ceiling", "fixedWalls"]
    for number, (name, count, start) in enumerate(patches, 1):
        count, start = int(count), int(start)
        received, mixing = on_patch("qr", name, count), on_patch("alphat", name, count)
        levels = None if name == "fixedWalls" else on_patch("T", name, count)
        area = radiation = convection = 0.0
        for k in range(count):
            low, high = corners(faces[start + k])
            axis = min(range(3), key=lambda d: high[d] - low[d])
            size = 1.0
            for d in range(3):
                if d != axis:
                    size *= high[d] - low[d]
            cell = owner[start + k]
            area += size
            radiation -= received[k] * size
            if levels:
                half = (highest[cell][axis] - lowest[cell][axis]) / 2
                convection += 1000 * (1.8e-5 / 0.7 + mixing[k]) * (levels[k] - temperature[cell]) / half * size
        file.write(f"{number},{area:.4f},{radiation:.2f},{convection:.2f}\n")


# 한 축에서 칸이 걸친 토막의 번호와 그 안의 길이. 칸이 토막보다 크면 여러 토막에 나누어 센다.
def shares(low, high, width):
    first, last = int((low + 1e-6) / width), int((high - 1e-6) / width)
    return [(block, min(high, (block + 1) * width) - max(low, block * width)) for block in range(first, last + 1)]


totals = defaultdict(lambda: [0.0, 0.0, 0.0])
for cell in range(len(temperature)):
    parts = [shares(low, high, width) for low, high, width in zip(lowest[cell], highest[cell], (1.0, 1.0, 0.5))]
    for (i, along), (j, across), (k, up) in product(*parts):
        block = totals[i, j, k]
        for number, value in enumerate((1.0, temperature[cell], incident[cell])):
            block[number] += along * across * up * value
with open(f"{output}_air.csv", "w") as file:
    file.write("x_m,y_m,z_m,volume_m3,temperature_K,incident_W_m2\n")
    for (i, j, k), (volume, warmth, light) in sorted(totals.items()):
        file.write(f"{i},{j},{k / 2},{volume:.4f},{warmth / volume:.3f},{light / volume:.2f}\n")
