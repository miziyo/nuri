# 혼합기의 반지름마다의 평균 (원주 속도, 반지름 속도의 크기, k)과 날개가 유체에 주는 토크를 계산한다. aerodynamic_tutorials.sh가 부른다.
# 쓰임: python3 -I mixer_profile.py <export_cells.jl의 CSV (U k nut)> <출력 CSV>
# 토크는 날개와 방해판 사이의 원을 지나는 각운동량이다 (두께 1 m, 밀도 1 kg/m³당): T = ∮ (u_r u_θ − (ν + ν_t) r ∂(u_θ/r)/∂r) r² dθ
import csv
import math
import sys

VISCOSITY = 1e-5
GAP = (0.052, 0.068)

rings = {}
with open(sys.argv[1]) as file:
    for row in csv.DictReader(file):
        x, y, u, v, k, eddy = (float(row[name]) for name in ("x", "y", "U_x", "U_y", "k", "nut"))
        radius, angle = math.hypot(x, y), math.atan2(y, x)
        cell = ((u * x + v * y) / radius, (v * x - u * y) / radius, k, eddy)
        rings.setdefault(round(radius, 5), []).append((angle, *cell))

radii = sorted(rings)
for cells in rings.values():
    cells.sort()
with open(sys.argv[2], "w") as file:
    file.write("radius,swirl,radial,k\n")
    for radius in radii:
        cells = rings[radius]
        swirl, k = (sum(cell[column] for cell in cells) / len(cells) for column in (2, 3))
        radial = math.sqrt(sum(cell[1] ** 2 for cell in cells) / len(cells))
        file.write(f"{radius:.6g},{swirl:.5g},{radial:.5g},{k:.5g}\n")

torques = []
for before, radius, after in zip(radii, radii[1:], radii[2:]):
    if GAP[0] < radius < GAP[1]:
        total = 0.0
        for (_, radial, swirl, _, eddy), inner, outer in zip(rings[radius], rings[before], rings[after]):
            slope = (outer[2] / after - inner[2] / before) / (after - before)
            total += radial * swirl - (VISCOSITY + eddy) * radius * slope
        torques.append(total / len(rings[radius]) * 2 * math.pi * radius ** 2)
print("torque per metre:", " ".join(f"{torque:.5f}" for torque in torques))
