# 두 포트 시험 CSV에 통합 손실 식을 맞춘다.
# 식: 손실 포트 L에서 t_L c(x) = t_L,이상, x = 4 t_L ω_L / p_th,
#     c(x) = (η_d + 1/η_r)/2 + (η_d − 1/η_r)/2 tanh x.
# η_d: L이 구동할 때, η_r: 다른 포트가 구동할 때.
# 이상 관계: t_1 = rho t_2 (부품으로 들어가는 토크·힘). 점성: 포트마다 t − μ ω.
import numpy as np, itertools
def interp_eta(T, table_T, table_eta):
    return np.interp(T, table_T, table_eta)
def fit(name, rho, eta_pair, pth, mu=(0.0, 0.0), thermal=None):
    d = np.loadtxt(f'data/probe_{name}.csv', delimiter=',')
    w = [d[:, 1], d[:, 3]]
    tq = [-d[:, 2] - mu[0] * w[0], -d[:, 4] - mu[1] * w[1]]
    if thermal is not None:
        T = d[:, 5]
        e1 = interp_eta(T, thermal[0], thermal[1]); e2 = interp_eta(T, thermal[0], thermal[2])
    else:
        e1 = np.full(len(w[0]), eta_pair[0]); e2 = np.full(len(w[0]), eta_pair[1])
    results = []
    for L in (0, 1):
        other = 1 - L
        ideal = rho * tq[1] if L == 0 else tq[0] / rho
        x = 4 * tq[L] * w[L] / pth
        for tag, ed, er in (('η_d=first', e1, e2), ('η_d=second', e2, e1)):
            c = (ed + 1 / er) / 2 + (ed - 1 / er) / 2 * np.tanh(x)
            results.append((np.max(np.abs(tq[L] * c - ideal)), f'loss port {L + 1}, {tag}'))
    results.sort()
    kin = d[:, 1] / np.where(np.abs(d[:, 3]) > 1e-9, d[:, 3], np.nan)
    print(f'{name}: w1/w2 = {np.nanmedian(kin):.10g}; best {results[0][0]:.3e} ({results[0][1]}), next {results[1][0]:.3e} ({results[1][1]})')
if __name__ == '__main__':
    fit('SG1', -0.5, (0.8, 0.8), 0.5, (0.1, 0.05))
    fit('WG1', -1/3, (0.8, 0.4), 0.5)
    fit('WG2', -1/3, (0.8, 0.4), 0.5, (0.1, 0.05))
    a, l, k = np.radians(10), np.radians(87), 0.12
    wg = (np.cos(a) - k*np.tan(l)) / (np.cos(a) + k/np.tan(l)); gw = (np.cos(a) - k/np.tan(l)) / (np.cos(a) + k*np.tan(l))
    print('WG7 geometric', wg, gw)
    fit('WG7', -1/3, (max(wg, 0), gw), 0.5)
    fit('WG7', -1/3, (wg, gw), 0.5)
    R = 2*np.pi/0.015
    fit('LS1', -1/R, (0.8, 0.4), 0.5, (0.01, 0.0))
    a, l, k = np.radians(14.5), np.radians(15), 0.08
    sn = (np.cos(a) - k*np.tan(l)) / (np.cos(a) + k/np.tan(l)); ns = (np.cos(a) - k/np.tan(l)) / (np.cos(a) + k*np.tan(l))
    print('LS2 geometric', sn, ns)
    fit('LS2', 1/R, (sn, max(ns, 0)), 0.5)
    fit('RP1', -0.1, (0.8, 0.8), 0.5, (0.01, 0.2))
    fit('CD1', 0.2, (0.4, 0.8), 0.5)
    fit('SGT', -0.5, None, 0.5, (0.1, 0.05), thermal=([280, 300, 320], [0.95, 0.9, 0.85], [0.95, 0.9, 0.85]))
    fit('CDT', 0.2, None, 0.5, thermal=([280, 300, 320], [0.95, 0.85, 0.8], [0.6, 0.5, 0.4]))
