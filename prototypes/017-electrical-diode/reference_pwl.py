# 시제품 017: ARGESIM C21 다이오드 RLC 회로, 구간 선형 다이오드의 기준해 (문제 기록 1.17 확인용).
# 회로식은 reference_ideal.jl 머리 주석과 같다. 다이오드 식만 다르다 (Simscape 구간 선형과 같은 식).
#   꺼짐 (u_D ≤ V_f): j_D = G_off u_D
#   켜짐 (u_D > V_f): j_D = (u_D − V_f) / R_on + G_off V_f
# 마디 A의 KCL i = (u_D − uC) / R2 + j_D에서 u_D를 모드마다 바로 구한다.
#   꺼짐: u_D = (i + uC / R2) / (1 / R2 + G_off)
#   켜짐: u_D = (i + uC / R2 + V_f / R_on − G_off V_f) / (1 / R2 + 1 / R_on)
#   L di/dt = u0 − R1 i − u_D,   C duC/dt = (u_D − uC) / R2
# 전환: u_D − V_f가 0을 지남 (꺼짐 → 켜짐은 위로, 켜짐 → 꺼짐은 아래로). 두 식은 u_D = V_f에서 이어진다.
# 두 방법(DOP853 rtol 1e-13, DOP853 rtol 1e-11)을 서로 비교한다.
# 사용: python -u reference_pwl.py 출력폴더
import sys
import os
import numpy as np
from scipy.integrate import solve_ivp

R1, R2, L, C, f = 1e3, 20.0, 25.3e-6, 100e-9, 0.15e6
VF, RON, GOFF = 0.01, 5.0, 1e-6
w = 2 * np.pi * f
T_END = 500e-6

def diode_voltage(conducting, i, uC):
    if conducting:
        return (i + uC / R2 + VF / RON - GOFF * VF) / (1 / R2 + 1 / RON)
    return (i + uC / R2) / (1 / R2 + GOFF)

def diode_current(conducting, uD):
    if conducting:
        return (uD - VF) / RON + GOFF * VF
    return GOFF * uD

def rhs(conducting):
    def f_(t, x):
        i, uC = x
        uD = diode_voltage(conducting, i, uC)
        return [(-np.sin(w * t) - R1 * i - uD) / L, (uD - uC) / (R2 * C)]
    return f_

def make_switch(conducting):
    # 시작점에서도 u_D − V_f가 0이므로 방향을 정해 시작점을 다시 잡지 않는다 (문제 기록 1.14).
    def switch(t, x):
        return diode_voltage(conducting, x[0], x[1]) - VF
    switch.terminal = True
    switch.direction = -1 if conducting else 1
    return switch

def solve(rtol, atol):
    t0, x0, conducting = 0.0, np.array([0.0, 0.0]), False
    pieces, events = [], []
    while t0 < T_END:
        s = solve_ivp(rhs(conducting), (t0, T_END), x0, method="DOP853", rtol=rtol, atol=atol,
                      dense_output=True, first_step=1e-12, events=make_switch(conducting))
        pieces.append((t0, s.t[-1], s.sol, conducting))
        if s.status != 1:
            break
        t0 = s.t_events[0][0]
        x0 = s.y_events[0][0]
        events.append(t0)
        conducting = not conducting
    return pieces, np.array(events)

def table(pieces, times):
    rows = []
    for t in times:
        for a, b, sol, conducting in pieces:
            if a - 1e-15 <= t <= b + 1e-15:
                i, uC = sol(t)
                uD = diode_voltage(conducting, i, uC)
                rows.append((t, i, uC, diode_current(conducting, uD), uD))
                break
    return np.array(rows)

folder = sys.argv[1]
os.makedirs(folder, exist_ok=True)
times = np.linspace(0, T_END, 5001)
pieces_a, events_a = solve(1e-13, 1e-16)
pieces_b, events_b = solve(1e-11, 1e-14)
a = table(pieces_a, times)
b = table(pieces_b, times)
scale = np.abs(a[:, 1:]).max(axis=0)
rel = np.abs(a[:, 1:] - b[:, 1:]).max(axis=0) / scale
print("pwl: DOP853 1e-13 vs 1e-11 max rel diff (i, uC, jD, uD) = " + ", ".join(f"{r:.1e}" for r in rel)
      + f"; switches {len(events_a)}/{len(events_b)}"
      + (f", max |dt| = {np.abs(events_a - events_b).max():.1e} s" if len(events_a) == len(events_b) else ""))
np.savetxt(os.path.join(folder, "c21_diode_pwl_samples.csv"), a, delimiter=",",
           header="t_s,i_A,uC_V,jD_A,uD_V", comments="", fmt="%.17e")
np.savetxt(os.path.join(folder, "c21_diode_pwl_switches.csv"), events_a, delimiter=",",
           header="t_s", comments="", fmt="%.17e")
