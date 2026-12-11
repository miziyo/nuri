# 두 포트 기어 시험 CSV에서 손실 식 후보의 잔차를 계산한다.
# 사용: python fit_two_port.py <csv> <ratio g> <sign s> <eta> <p_th> <mu_a> <mu_b>
# 포트 a = B, b = F. ω_B = s g ω_F. 이상 토크 관계 t_F = −s g t_B (동력 보존).
import sys, numpy as np
path = sys.argv[1]; g = float(sys.argv[2]); s = float(sys.argv[3])
eta = float(sys.argv[4]); pth = float(sys.argv[5]); mua = float(sys.argv[6]); mub = float(sys.argv[7])
d = np.loadtxt(path, delimiter=',')
t, wa, fa, wb, fb = d[:, 0], d[:, 1], d[:, 2], d[:, 3], d[:, 4]
print('kinematic residual:', f'{np.max(np.abs(wa - s * g * wb)):.2e}')
def trq(tl, w, e=eta):
    x = 4 * tl * w / pth
    return tl / (2 * e) * ((1 - e**2) * np.tanh(x) + 2 * e - e**2 - 1)
for sign in (1, -1):
    ma = sign * fa - mua * wa; mb = sign * fb - mub * wb
    cands = {
        'tF = -s g tB + Trq(tF, wF)': mb - (-s * g * ma + trq(mb, wb)),
        'tF = -s g tB - Trq(tF, wF)': mb - (-s * g * ma - trq(mb, wb)),
        'tB = -tF/(s g) + Trq(tB, wB)': ma - (-mb / (s * g) + trq(ma, wa)),
        'tB = -tF/(s g) - Trq(tB, wB)': ma - (-mb / (s * g) - trq(ma, wa)),
    }
    print(' sensor sign', sign, 'power loss range', f'{np.min(ma*wa+mb*wb):.3f}..{np.max(ma*wa+mb*wb):.3f}')
    for k, v in cands.items():
        print('   ', k, f'{np.max(np.abs(v)):.3e}')
