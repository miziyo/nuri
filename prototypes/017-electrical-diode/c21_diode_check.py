# C21 다이오드 RLC 크기 확인 (빠른 점검용). 물리 유도: 다이오드 양극 = 마디 A, 음극 = 접지.
# j_D: 마디 A에서 접지로 다이오드를 지나는 전류. 가지(R2+C) 전류 = i - j_D.
# L di/dt = u0 - R1 i - uD,  C duC/dt = i - j_D,  uD = R2 (i - j_D) + uC
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
R1, R2, L, C, IS, UT, f = 1e3, 20.0, 25.3e-6, 100e-9, 1e-8, 26e-3, 0.15e6
u0 = lambda t: -np.sin(2*np.pi*f*t)
def jd_of(model, i, uC):
    if model == "shortcut":
        uD_lock = R2*i + uC
        return 0.0 if uD_lock <= 0 else i + uC/R2   # 켜짐: uD = 0
    g = lambda j: j - shock(model, R2*(i - j) + uC)
    lo, hi = -1e-3, 1e-1
    return brentq(g, lo, hi, xtol=1e-22, rtol=1e-15)
def shock(model, uD):
    if model == "cutoff":
        return 0.0 if uD < 0 else IS*np.expm1(uD/UT)
    return IS*np.expm1(uD/UT)
def rhs(model):
    def f_(t, x):
        i, uC = x
        j = jd_of(model, i, uC)
        uD = R2*(i - j) + uC
        return [(u0(t) - R1*i - uD)/L, (i - j)/C]
    return f_
for model in ["shortcut", "cutoff", "full"]:
    s = solve_ivp(rhs(model), (0, 500e-6), [0.0, 0.0], method="RK45", rtol=1e-9, atol=1e-13, max_step=2e-8, dense_output=True)
    t = np.linspace(300e-6, 500e-6, 20001)
    X = s.sol(t)
    J = np.array([jd_of(model, a, b) for a, b in X.T])
    UD = R2*(X[0]-J) + X[1]
    print(f"{model:9s} |i|max={abs(X[0]).max():.3e} A  |uC|max={abs(X[1]).max():.3e} V  jD range=[{J.min():.3e},{J.max():.3e}] A  uD range=[{UD.min():.3e},{UD.max():.3e}] V  nfev={s.nfev}")
