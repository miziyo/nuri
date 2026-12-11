# 세 포트 시험: 열 순서 t, (ω, 센서) × 3. 포트 이름은 names로 준다.
# 1) 운동학: ω_k3 = a ω_k2 + b ω_k1 형태를 최소제곱으로 맞춘다 (k1 = C).
# 2) 손실: 손실 포트 L (S 또는 W/P)의 토크와 상대 속도 (ω_L − ω_C)로 통합 식을 검사한다.
import numpy as np
def load(name):
    d = np.loadtxt(f'data/probe_{name}.csv', delimiter=',')
    w = {i: d[:, 1 + 2 * i] for i in range(3)}
    t = {i: -d[:, 2 + 2 * i] for i in range(3)}
    return w, t
def kinematics(name, names):
    w, _ = load(name)
    # ω_2 = a ω_1 + b ω_0
    A = np.column_stack([w[1], w[0]])
    coef, *_ = np.linalg.lstsq(A, w[2], rcond=None)
    res = np.max(np.abs(A @ coef - w[2]))
    print(f'{name}: ω_{names[2]} = {coef[0]:.12g} ω_{names[1]} + {coef[1]:.12g} ω_{names[0]}  (residual {res:.1e})')
    return coef
def loss(name, names, a, eta_pair, pth, loss_port, mu=None):
    # 이상: 운동학 ω2 = a ω1 + b ω0 → t1 = −a t2, t0 = −b t2 (동력 보존).
    w, t = load(name)
    if mu is not None:
        for port, rel_port, coeff in mu:
            rel = w[port] - w[rel_port]
            t[port] = t[port] - coeff * rel
            t[rel_port] = t[rel_port] + coeff * rel
    out = []
    for L in (1, 2):
        ideal = (-t[1] / a) if L == 2 else (-a * t[2])
        rel = w[L] - w[0]
        x = 4 * t[L] * rel / pth
        for tag, ed, er in (('first', eta_pair[0], eta_pair[1]), ('second', eta_pair[1], eta_pair[0])):
            c = (ed + 1 / er) / 2 + (ed - 1 / er) / 2 * np.tanh(x)
            out.append((np.max(np.abs(t[L] * c - ideal)), f'loss port {names[L]}, η_d={tag}'))
    out.sort()
    sumres = np.max(np.abs(t[0] + t[1] * 0 + t[2] * 0))
    print(f'   {name}: best {out[0][0]:.3e} ({out[0][1]}); next {out[1][0]:.3e} ({out[1][1]})')
if __name__ == '__main__':
    for n in ('BV0', 'BV2'):
        kinematics(n, ('C', 'P', 'S'))
    a = kinematics('BV1', ('C', 'P', 'S'))[0]
    loss('BV1', ('C', 'P', 'S'), a, (0.8, 0.8), 0.5, 2, mu=[(2, 0, 0.1)])
    a2 = kinematics('BV2', ('C', 'P', 'S'))[0]
    loss('BV2', ('C', 'P', 'S'), a2, (0.8, 0.8), 0.5, 2)
    loss('BV3', ('C', 'P', 'S'), a, (0.8, 0.8), 0.5, 2)
    a = kinematics('SW0', ('C', 'W', 'S'))[0]
    loss('SW1', ('C', 'W', 'S'), a, (0.8, 0.4), 0.5, 2, mu=[(1, 0, 0.1), (2, 0, 0.05)])
    loss('SW2', ('C', 'W', 'S'), a, (0.8, 0.4), 0.5, 2)
