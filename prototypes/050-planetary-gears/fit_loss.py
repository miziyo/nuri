# 050 시험: 측정 토크에 손실 식 후보를 맞춘다. Trq(t, w) = t/(2η)((1−η²)tanh(4 t w/p) + 2η − η² − 1).
import numpy as np, itertools
from scipy.optimize import brentq
eta, pthr = 0.9, 0.5
def trq(t, w):
    return t/(2*eta)*((1-eta**2)*np.tanh(4*t*w/pthr) + 2*eta - eta**2 - 1)
def solve_implicit(k, ty, w):
    # t_X = k t_Y + Trq(t_X, w)
    f = lambda tx: tx - k*ty - trq(tx, w)
    return brentq(f, -1e3, 1e3)
def check(name, g, mu, kin, cases):
    d = np.loadtxt(f'data/loss_{name}.csv', delimiter=',')
    t, wa, wb, w3, ta, tb = d.T
    best = []
    for label, fn in cases:
        for s3, sa in itertools.product((1, -1), (1, -1)):
            pred = np.array([fn(s3*1.0, wa[i], wb[i], w3[i]) for i in range(len(t))])
            pred = pred + mu*(wa - wb)  # 점성: a 포트와 C 사이
            r = np.max(np.abs(sa*ta - pred))
            best.append((r, label, s3, sa))
    best.sort()
    for b in best[:3]:
        print(name, 'resid %.2e' % b[0], b[1], 's3', b[2], 'sa', b[3])
# PP1: a=Pi, b=C, 3=Po. 소스: t_Pi = t_Po/r + Trq(t_Pi, wPi−wC), r = 2.
check('PP1', 2, 0.1, None, [
    ('Pi implicit', lambda t3, wa, wb, w3: solve_implicit(1/2, t3, wa - wb)),
])
# SP: g = 2. 이상: g τS + τP = 0.
sp = [
    ('X=S implicit tS=-tP/g+Trq(tS,wS-wC)', None),
]
def sp_cases(a_is_S):
    g = 2.0
    out = []
    if a_is_S:
        # a = S (측정), 3 = P (알려진 토크)
        out.append(('X=S: tS=-tP/g+Trq(tS,wS-wC)', lambda tP, wS, wC, wP: solve_implicit(-1/g, tP, wS - wC)))
        out.append(('X=S: tS=-tP/g+Trq(tS,wP-wC)', lambda tP, wS, wC, wP: solve_implicit(-1/g, tP, wP - wC)))
        out.append(('X=P: tP=-g tS+Trq(tP,wP-wC)', lambda tP, wS, wC, wP: (trq(tP, wP - wC) - tP)/g))
        out.append(('X=P: tP=-g tS+Trq(tP,wS-wC)', lambda tP, wS, wC, wP: (trq(tP, wS - wC) - tP)/g))
        out.append(('X=S scaled: tS=-tP/g+Trq(tS,wS-wC)/g', lambda tP, wS, wC, wP: brentq(lambda x: x + tP/g - trq(x, wS-wC)/g, -1e3, 1e3)))
    else:
        # a = P (측정), 3 = S (알려진 토크)
        out.append(('X=S: tS=-tP/g+Trq(tS,wS-wC)', lambda tS, wP, wC, wS: g*(trq(tS, wS - wC) - tS)))
        out.append(('X=P: tP=-g tS+Trq(tP,wP-wC)', lambda tS, wP, wC, wS: solve_implicit(-g, tS, wP - wC)))
        out.append(('X=P: tP=-g tS+Trq(tP,wS-wC)', lambda tS, wP, wC, wS: solve_implicit(-g, tS, wS - wC)))
        out.append(('X=S scaled', lambda tS, wP, wC, wS: g*(trq(tS, wS - wC)/g - tS)))
    return out
check('SP1', 2, 0.1, None, sp_cases(True))
check('SP2', 2, 0.0, None, sp_cases(False))
def rp_cases(a_is_R):
    g = 3.0
    out = []
    # 이상: g τP + τR = 0
    if a_is_R:
        out.append(('X=P: tP=-tR/g+Trq(tP,wP-wC)', lambda tP, wR, wC, wP: None))
        out.append(('X=R: tR=-g tP+Trq(tR,wR-wC)', lambda tP, wR, wC, wP: solve_implicit(-g, tP, wR - wC)))
        out.append(('X=P solve tR: tP=-tR/g+Trq(tP,wP-wC)', lambda tP, wR, wC, wP: g*(trq(tP, wP - wC) - tP)))
        out.append(('X=R: tR=-g tP+Trq(tR,wP-wC)', lambda tP, wR, wC, wP: solve_implicit(-g, tP, wP - wC)))
    else:
        out.append(('X=P: tP=-tR/g+Trq(tP,wP-wC)', lambda tR, wP, wC, wR: solve_implicit(-1/g, tR, wP - wC)))
        out.append(('X=R: tR=-g tP+Trq(tR,wR-wC)', lambda tR, wP, wC, wR: (trq(tR, wR - wC) - tR)/g))
    return [c for c in out if c[1](1.0, 0.1, 0.2, 0.3) is not None]
check('RP1', 3, 0.1, None, rp_cases(True))
check('RP2', 3, 0.0, None, rp_cases(False))
