"""작업 312r: Magnetic Core의 자기 특성 방식이 쓰는 Jiles-Atherton 값을 처음 자화 곡선에서 찾는다.

입력: benchmarks/data/simscape_lib_electrical_312r_mc_map.csv (lib_electrical_312r_probe.m이 쓴다)
출력: benchmarks/data/simscape_lib_electrical_312r_mc_parameters.csv
조건: Hc = 151 A/m, Bs = 1.25 T. 결과는 Hc로 나눈 값이다. Ms = Bs/mu0은 모든 조건에서 같다. c는 대부분 0.001이다.
설명: docs/problems/312r-pc-probe.md
"""
import csv
import os

import numpy as np
from scipy.optimize import least_squares

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
NAME = 'simscape_lib_electrical_312r_%s.csv'
COERCIVITY = 151.0                          # A/m
SATURATION = 1.25 / (4e-7 * np.pi)          # Ms, A/m


def langevin(x):
    return 1 / np.tanh(x) - 1 / x


def langevin_slope(x):
    return 1 / x**2 - 1 / np.sinh(np.minimum(x, 300.0))**2


def slope(field, magnetization, shape, pinning, reversible, coupling):
    """처음 자화 곡선 (H가 커지는 방향)의 dM/dH. field는 유효 자기장 H + alpha*M이다."""
    ideal = SATURATION * langevin(field / shape)
    irreversible = (magnetization - reversible * ideal) / (1 - reversible)
    gap = ideal - irreversible
    reversible_slope = reversible * SATURATION / shape * langevin_slope(field / shape)
    return ((1 - reversible) * gap / (pinning - coupling * gap) + reversible_slope) / (1 - coupling * reversible_slope)


def fit(rows):
    applied, magnetization, field, measured = rows.T
    strong = magnetization > 0.3 * magnetization.max()
    coupling = np.median((field - applied)[strong] / magnetization[strong])
    keep = field > 1.0

    def residual(logs):
        value = slope(field[keep], magnetization[keep], *np.exp(logs), coupling)
        return np.log(np.maximum(value, 1e-3)) - np.log(measured[keep])

    best = None
    for shape in (75.0, 40.0, 60.0, 110.0, 150.0, 200.0, 25.0):
        for pinning in (160.0, 80.0, 320.0):
            for reversible in (0.001, 0.03, 0.2):
                result = least_squares(residual, np.log([shape, pinning, reversible]), bounds=([0, 0, -12], [8, 8, -0.05]),
                                       x_scale=0.1, ftol=1e-15, xtol=1e-15, gtol=1e-15, max_nfev=300)
                error = np.abs(result.fun).max()
                if best is None or error < best[0]:
                    best = (error, *np.exp(result.x))
                if error < 1e-6:
                    return coupling, best
    return coupling, best


def main():
    data = np.loadtxt(os.path.join(FOLDER, NAME % 'mc_map'), delimiter=',', skiprows=1)
    with open(os.path.join(FOLDER, NAME % 'mc_parameters'), 'w', newline='\n') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['Br_per_Bs', 'Hs_per_Hc', 'a_per_Hc', 'k_per_Hc', 'alpha_Ms_per_Hc', 'c', 'largest_log_slope_error'])
        for condition in np.unique(data[:, 0]):
            rows = data[data[:, 0] == condition]
            coupling, (error, shape, pinning, reversible) = fit(rows[:, 3:7])
            values = [rows[0, 1], rows[0, 2], shape / COERCIVITY, pinning / COERCIVITY, coupling * SATURATION / COERCIVITY, reversible]
            writer.writerow(['%.9g' % v for v in values] + ['%.1e' % error])


if __name__ == '__main__':
    main()
