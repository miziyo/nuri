# 시제품 017: 이상 다이오드 기준해의 독립 교차 확인.
# 닫힌 해(reference_ideal.jl)와 다른 방법으로 푼다: scipy DOP853 + 사건 위치 찾기, 모드마다 따로 적분.
# 같은 회로식 (reference_ideal.jl 머리 주석)을 Float64로 다시 쓴다.
# 사용: python check_ideal.py results/c21_diode_ideal_events.csv results/c21_diode_ideal_samples.csv
import sys
import numpy as np
from scipy.integrate import solve_ivp

R1, R2, L, C, f = 1e3, 20.0, 25.3e-6, 100e-9, 0.15e6
w = 2 * np.pi * f
T_END = 500e-6

def u0(t):
    return -np.sin(w * t)

def locking(t, x):
    i, uC = x
    return [(u0(t) - (R1 + R2) * i - uC) / L, i / C]

def conducting(t, x):
    i, uC = x
    return [(u0(t) - R1 * i) / L, -uC / (R2 * C)]

def guard_lock(t, x):          # u_D, 위로 지나면 켜짐
    return R2 * x[0] + x[1]
guard_lock.terminal = True
guard_lock.direction = 1

def guard_cond(t, x):          # j_D, 아래로 지나면 꺼짐
    return x[0] + x[1] / R2
guard_cond.terminal = True
guard_cond.direction = -1

def solve(rtol, atol):
    t0, x0, mode = 0.0, np.array([0.0, 0.0]), "locking"
    events, pieces = [], []
    while t0 < T_END:
        rhs, g = (locking, guard_lock) if mode == "locking" else (conducting, guard_cond)
        s = solve_ivp(rhs, (t0, T_END), x0, method="DOP853", rtol=rtol, atol=atol,
                      events=g, dense_output=True, first_step=1e-12)
        pieces.append((t0, s.t[-1], mode, s.sol))
        if s.status != 1:
            break
        t0 = s.t_events[0][0]
        x0 = s.y_events[0][0]
        mode = "conducting" if mode == "locking" else "locking"
        events.append(t0)
        t0 = t0 + 1e-16  # 같은 사건을 다시 잡지 않도록
    return np.array(events), pieces

def sample(pieces, t):
    for a, b, mode, sol in pieces:
        if a - 1e-15 <= t <= b + 1e-15:
            i, uC = sol(t)
            return i, uC
    raise ValueError(t)

ref_events = np.loadtxt(sys.argv[1], delimiter=",", skiprows=1, usecols=1)
ref = np.loadtxt(sys.argv[2], delimiter=",", skiprows=1)
for rtol in [1e-8, 1e-10, 1e-12, 1e-13]:
    events, pieces = solve(rtol, rtol * 1e-3)
    n = min(len(events), len(ref_events))
    dt = np.abs(events[:n] - ref_events[:n]).max()
    di = max(abs(sample(pieces, t)[0] - i) for t, i in zip(ref[:, 0], ref[:, 1]))
    duc = max(abs(sample(pieces, t)[1] - u) for t, u in zip(ref[:, 0], ref[:, 2]))
    print(f"rtol={rtol:.0e}: events {len(events)} (ref {len(ref_events)}), max |Δt_event| = {dt:.2e} s, "
          f"max |Δi| = {di:.2e} A (rel {di / abs(ref[:, 1]).max():.1e}), max |ΔuC| = {duc:.2e} V (rel {duc / abs(ref[:, 2]).max():.1e})")
