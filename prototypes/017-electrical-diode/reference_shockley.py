# 시제품 017: ARGESIM C21 다이오드 RLC 회로, Shockley 다이오드 두 형태의 기준해.
# 회로식은 reference_ideal.jl 머리 주석과 같다. 다이오드 식만 다르다.
#   전체 곡선 (full):   j_D = I_S (exp(u_D / U_T) − 1)            모든 u_D
#   C21 차단형 (cutoff): j_D = I_S (exp(u_D / U_T) − 1) (u_D > 0),  0 (u_D ≤ 0)   정의 식 (34)
# u_D는 u_D = R2 (i − j_D) + uC를 만족한다. u_D에 대해 단조 증가하는 식이므로 Newton 법으로 푼다.
#
# 닫힌 해가 없으므로 Float64 고정밀 수치해를 쓴다. 정확도는 두 방법(DOP853, Radau)의 차이와
# 이상 다이오드에서 같은 방법이 닫힌 해와 맞는 정도(check_ideal.py: 상대 약 1e-10)로 보인다.
# 차단형은 u_D = 0에서 우변의 기울기가 꺾이므로 그 점에서 적분을 나눈다.
#
# 사용: python -u reference_shockley.py 출력폴더 [형태...]   (형태: full, cutoff. 기본은 둘 다)
# 둘째 방법: 전체 곡선은 Radau (rtol 1e-12), 차단형은 DOP853 (rtol 1e-11).
#   차단형은 꺾이는 점마다 다시 시작하므로 Radau가 매우 느리다 (30분 넘게 걸려 멈춤, 문제 기록 1.14).
import sys
import os
import numpy as np
from scipy.integrate import solve_ivp

R1, R2, L, C, f = 1e3, 20.0, 25.3e-6, 100e-9, 0.15e6
IS, UT = 1e-8, 26e-3
w = 2 * np.pi * f
T_END = 500e-6

def u0(t):
    return -np.sin(w * t)

def diode_current(form, uD):
    if form == "cutoff" and uD <= 0:
        return 0.0
    return IS * np.expm1(uD / UT)

def solve_diode_voltage(form, i, uC):
    # F(uD) = uD − R2 (i − j_D(uD)) − uC = 0. F는 단조 증가한다.
    uD = R2 * i + uC
    if form == "cutoff" and uD <= 0:
        return uD
    for iteration in range(60):
        jD = IS * np.expm1(uD / UT)
        F = uD - R2 * (i - jD) - uC
        dF = 1.0 + R2 * IS * np.exp(uD / UT) / UT
        step = F / dF
        uD -= step
        if abs(step) <= 1e-17 + 1e-15 * abs(uD):
            break
    if form == "cutoff" and uD < 0:
        uD = 0.0
    return uD

def rhs(form):
    def f_(t, x):
        i, uC = x
        uD = solve_diode_voltage(form, i, uC)
        jD = diode_current(form, uD)
        return [(u0(t) - R1 * i - uD) / L, (i - jD) / C]
    return f_

def make_kink(direction):
    # 차단형의 꺾이는 점: 다이오드가 꺼져 있을 때의 u_D = R2 i + uC가 0을 지나는 곳.
    # 구간을 시작하는 점에서도 이 값이 0(또는 0에 아주 가까움)이다. 방향을 정하지 않으면
    # scipy가 시작점을 다시 사건으로 잡아 t0가 1e-16씩만 늘어난다 (문제 기록 1.14).
    # 그래서 꺾이는 방향을 번갈아 감시한다.
    def kink(t, x):
        return R2 * x[0] + x[1]
    kink.terminal = True
    kink.direction = direction
    return kink

def solve(form, method, rtol, atol):
    t0, x0 = 0.0, np.array([0.0, 0.0])
    pieces, events = [], []
    # t = 0에서 u0 = −sin(ωt)라 i가 음으로 가므로 R2 i + uC는 0에서 아래로 내려간다.
    # 따라서 첫 사건은 위로 0을 지나는 곳이다.
    direction = 1
    while t0 < T_END:
        options = dict(method=method, rtol=rtol, atol=atol, dense_output=True, first_step=1e-12)
        if form == "cutoff":
            options["events"] = make_kink(direction)
        s = solve_ivp(rhs(form), (t0, T_END), x0, **options)
        pieces.append((t0, s.t[-1], s.sol))
        if s.status != 1:
            break
        t0 = s.t_events[0][0]
        x0 = s.y_events[0][0]
        events.append(t0)
        direction = -direction
    return pieces, np.array(events)

def sample(pieces, t):
    for a, b, sol in pieces:
        if a - 1e-15 <= t <= b + 1e-15:
            return sol(t)
    raise ValueError(t)

def table(form, pieces, times):
    rows = []
    for t in times:
        i, uC = sample(pieces, t)
        uD = solve_diode_voltage(form, i, uC)
        rows.append((t, i, uC, diode_current(form, uD), uD))
    return np.array(rows)

folder = sys.argv[1]
os.makedirs(folder, exist_ok=True)
times = np.linspace(0, T_END, 5001)
forms = sys.argv[2:] if len(sys.argv) > 2 else ["full", "cutoff"]
second_method = {"full": ("Radau", 1e-12, 1e-15), "cutoff": ("DOP853", 1e-11, 1e-14)}
for form in forms:
    pieces_a, events_a = solve(form, "DOP853", 1e-13, 1e-16)
    method_b, rtol_b, atol_b = second_method[form]
    pieces_b, events_b = solve(form, method_b, rtol_b, atol_b)
    a = table(form, pieces_a, times)
    b = table(form, pieces_b, times)
    scale = np.abs(a[:, 1:]).max(axis=0)
    rel = (np.abs(a[:, 1:] - b[:, 1:]).max(axis=0) / scale)
    print(f"{form:6s}: DOP853 vs {method_b} max rel diff (i, uC, jD, uD) = " + ", ".join(f"{r:.1e}" for r in rel)
          + f"; kinks {len(events_a)}/{len(events_b)}" + (f", max |Δt_kink| = {np.abs(events_a - events_b).max():.1e} s" if len(events_a) and len(events_a) == len(events_b) else ""))
    print(f"        max |i| {scale[0]:.4e} A, max |uC| {scale[1]:.4e} V, jD in [{a[:, 3].min():.4e}, {a[:, 3].max():.4e}] A, uD in [{a[:, 4].min():.4e}, {a[:, 4].max():.4e}] V")
    np.savetxt(os.path.join(folder, f"c21_diode_shockley_{form}_samples.csv"), a, delimiter=",",
               header="t_s,i_A,uC_V,jD_A,uD_V", comments="", fmt="%.17e")
    if form == "cutoff":
        np.savetxt(os.path.join(folder, "c21_diode_shockley_cutoff_kinks.csv"), events_a, delimiter=",",
                   header="t_s", comments="", fmt="%.17e")
