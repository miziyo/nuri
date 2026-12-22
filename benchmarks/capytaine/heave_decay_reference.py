# 108c. 물에 뜬 공의 상하 자유 감쇠 기준 해: 선형 퍼텐셜 이론의 전체 식 (Cummins 1962).
#   (m + A_inf) z'' + int_0^t K(t - s) z'(s) ds + C z = 0,   K(t) = (2/pi) int B(w) cos(w t) dw
# 부가 질량 A(w)와 감쇠 B(w)는 경계 요소 코드 Capytaine으로 구한다. 조건은 Kramer 외 (2021, Energies 14, 269)다.
# 실행: pip install capytaine numpy && python heave_decay_reference.py ../data/flow3d/heave_decay_linear.csv
import sys

import capytaine as cpt
import numpy as np

RADIUS = 0.15
MASS = 7.056
DENSITY = 998.2
GRAVITY = 9.82
DEPTH = 0.9
PANELS = 32
TIME_STEP = 0.001
END_TIME = 2.3

cpt.set_logging("ERROR")
mesh = cpt.mesh_sphere(radius=RADIUS, center=(0, 0, 0), resolution=(PANELS, 2 * PANELS), faces_max_radius=None).immersed_part()
body = cpt.FloatingBody(mesh, lid_mesh=mesh.generate_lid(), name="sphere")
body.add_translation_dof(name="Heave")
solver = cpt.BEMSolver()


def coefficients(omega):
    depth = DEPTH if np.isfinite(omega) else np.inf
    problem = cpt.RadiationProblem(body=body, radiating_dof="Heave", omega=omega, water_depth=depth, rho=DENSITY, g=GRAVITY)
    result = solver.solve(problem)
    return result.added_masses["Heave"], result.radiation_dampings["Heave"]


added, damping = coefficients(8.30)
print(f"A(8.30) = {added:.3f} kg (Kramer: 2.97), B(8.30) = {damping:.3f} N s/m (Kramer: 13.95)")
added_infinite = coefficients(np.inf)[0]

# B(w)를 24 rad/s까지 풀고 그 위는 거듭제곱 꼬리로 잇는다.
omegas = np.linspace(1.1, 24, 70)
dampings = np.array([coefficients(omega)[1] for omega in omegas])
fine = np.linspace(0, 300, 30001)
curve = np.interp(fine, np.r_[0, omegas], np.r_[0, dampings])
exponent = -np.log(dampings[-1] / dampings[-20]) / np.log(omegas[-1] / omegas[-20])
tail = fine > omegas[-1]
curve[tail] = dampings[-1] * (fine[tail] / omegas[-1]) ** (-exponent)

times = np.arange(0, END_TIME, TIME_STEP)
kernel = np.array([2 / np.pi * np.trapezoid(curve * np.cos(fine * t), fine) for t in times])
stiffness = DENSITY * GRAVITY * np.pi * RADIUS**2
height = np.zeros(len(times))
speed = np.zeros(len(times))
height[0] = 1.0
for n in range(len(times) - 1):
    memory = TIME_STEP * (kernel[n:0:-1] @ speed[1:n + 1]) if n else 0.0
    speed[n + 1] = speed[n] - TIME_STEP * (stiffness * height[n] + memory) / (MASS + added_infinite)
    height[n + 1] = height[n] + TIME_STEP * speed[n + 1]

np.savetxt(sys.argv[1], np.c_[times, height][::10], delimiter=",", header="time_s,height_over_drop", comments="", fmt="%.6g")
