# 시제품 017: 반파 정류기의 자체 기준해 (문제 기록 1.20, 1.23).
# 회로: 원천 V_s = 5 sin(2π 50 t) V - 지수 다이오드 - 출력 마디 - (1 kΩ ‖ 10 µF) - 접지. 40 ms.
# 다이오드 전압 u_D = V_s − uC이므로 대수식이 없다:
#   C duC/dt = I_S (exp((V_s − uC) / (N U_T)) − 1) − uC / R
#   I_S = 1e-12 A, N = 1.8, U_T = k T / q (T = 298.15 K, Simscape 25 °C와 같다)
# 두 방법(DOP853 rtol 1e-13, Radau rtol 1e-12)을 서로 비교한다.
# 사용: python -u reference_rectifier.py 출력폴더
import sys
import os
import numpy as np
from scipy.integrate import solve_ivp

BOLTZMANN = 1.380649e-23
CHARGE = 1.602176634e-19
UT = BOLTZMANN * 298.15 / CHARGE
IS, N, R, C = 1e-12, 1.8, 1e3, 10e-6
T_END = 40e-3

def rhs(t, x):
    uC = x[0]
    uD = 5.0 * np.sin(2 * np.pi * 50 * t) - uC
    iD = IS * np.expm1(uD / (N * UT))
    return [(iD - uC / R) / C]

def jac(t, x):
    uC = x[0]
    uD = 5.0 * np.sin(2 * np.pi * 50 * t) - uC
    return [[(-IS * np.exp(uD / (N * UT)) / (N * UT) - 1 / R) / C]]

folder = sys.argv[1]
os.makedirs(folder, exist_ok=True)
times = np.linspace(0, T_END, 4001)
a = solve_ivp(rhs, (0, T_END), [0.0], method="DOP853", rtol=1e-13, atol=1e-16, t_eval=times, dense_output=True)
b = solve_ivp(rhs, (0, T_END), [0.0], method="Radau", rtol=1e-12, atol=1e-15, jac=jac, t_eval=times)
diff = np.abs(a.y[0] - b.y[0]).max()
print(f"rectifier: U_T = {UT:.10e} V; DOP853 1e-13 vs Radau 1e-12 max |uC diff| = {diff:.2e} V; "
      f"max uC = {a.y[0].max():.9f} V; steps {a.t.size} / {b.t.size}; nfev {a.nfev} / {b.nfev}")
np.savetxt(os.path.join(folder, "rectifier_reference.csv"), np.column_stack([times, a.y[0]]),
           delimiter=",", header="t_s,uC_V", comments="", fmt="%.17e")
