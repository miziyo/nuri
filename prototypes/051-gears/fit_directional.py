# 방향별 효율 혼합 식 후보 검사.
# 후보: t_a c(x) = i,  i = 이상 토크 (포트 b에서 옮긴 값), c(x) = (η_d + 1/η_r)/2 + (η_d − 1/η_r)/2 tanh(x)
#   x = 4 t_a w_a / p_th (포트 a의 동력) 또는 4 t_b w_b / p_th.
# η_d: 포트 a가 구동할 때 효율, η_r: 포트 b가 구동할 때 효율.
import sys, numpy as np
def run(n, ratio, eta_a_drives, eta_b_drives, pth, mua=0.0, mub=0.0):
    d = np.loadtxt(f'data/probe_{n}.csv', delimiter=',')
    t, w1, f1, w2, f2 = d[:, :5].T
    ta = -f1 - mua * w1
    tb = -f2 - mub * w2
    i = ratio * tb   # 이상 관계 t_a = ratio t_b
    best = []
    for label, x in [('x from a', 4 * ta * w1 / pth), ('x from b', -4 * tb * w2 / pth), ('x from i', 4 * i * w1 / pth)]:
        for ed, er, tag in [(eta_a_drives, eta_b_drives, 'a-drive eff as given'), (eta_b_drives, eta_a_drives, 'swapped')]:
            # a가 구동 (x > 0): t_a = i / η_d  →  c = η_d. b가 구동: t_a = i η_r → c = 1/η_r.
            c = (ed + 1 / er) / 2 + (ed - 1 / er) / 2 * np.tanh(x)
            res = np.max(np.abs(ta * c - i))
            # t_a 대신 손실을 i 쪽에 두는 꼴: t_a = i / c' 와 같은 식 (같음). 다른 꼴: t_a = i (1/c 평균) 등
            c2 = (1 / ed + er) / 2 + (1 / ed - er) / 2 * np.tanh(x)
            res2 = np.max(np.abs(ta - i * c2))
            best.append((res, f'{label} {tag} t_a c = i'))
            best.append((res2, f'{label} {tag} t_a = i c2'))
    best.sort()
    print(n)
    for r, k in best[:4]:
        print(f'   {r:.3e}  {k}')
if __name__ == '__main__':
    run('WG1', 1/3, 0.8, 0.4, 0.5)
    run('CD1', 0.2, 0.4, 0.8, 0.5)
    run('WG3', -1/3, 0.8, 0.4, 0.5)
