"""편집한 5셀 예제 전용 독립 검산. Nuri의 행렬, 온도, 열원 파일을 입력으로 쓰지 않는다.

전지와 냉각판을 경계 정렬 유한체적으로 나누고 시간은 Crank–Nicolson으로 적분한다.
각 직육면체 안에서는 축마다 열용량 가중 직교변환을 쓴다. 모든 모드를 유지한다.
출력의 온도는 K, 시각은 s, 누적 열량은 J이다. 제품의 해석 경로와 독립적인 비교용이다.
"""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.linalg import eigh_tridiagonal
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import splu


CELLS = ("C01", "C02", "C03", "C04", "셀-05")
SLOTS = ((2, 2), (2, 1), (3, 1), (1, 2), (1, 1))
OHMS = np.array([0.006, 0.009, 0.012, 0.007, 0.014])
COOLANT_K = 293.15
INITIAL_K = 298.15
CELL_K = 2.4
PLATE_K = 160.0
CELL_RHO_C = 2400.0 * 900.0
PLATE_RHO_C = 2700.0 * 900.0
TIMES_S = np.arange(0, 601, 10)
# 전류의 제곱을 기록한 다음 전력 표본 사이를 선형으로 잇는다.
CURRENT_SQUARED = np.interp(TIMES_S, [0, 60, 240, 300, 600], [0, 12, 12, 0, 0]) ** 2


def axis(width, film=0.0):
    """폭이 다른 두 칸의 열저항을 합쳐 대칭형 1차원 확산 연산자를 구성한다."""
    face = 2 / (width[1:] + width[:-1])
    diagonal = np.r_[face, 0] + np.r_[0, face]
    diagonal[0] += film
    off_diagonal = -face / np.sqrt(width[:-1] * width[1:])
    rates, vectors = eigh_tridiagonal(diagonal / width, off_diagonal)
    if film == 0:
        # 양쪽 단열의 일정한 온도장은 열을 잃지 않는다.
        rates[0] = 0.0
    return rates, vectors


class Block:
    """열용량으로 가중한 온도를 세 축에서 변환한다. tau는 시간 간격의 절반이다."""

    def __init__(self, x, y, nz, dz, conductivity, capacity, tau, film=0.0):
        self.sqrt_area = np.sqrt(np.outer(x, y))
        self.capacity_per_area = capacity * dz
        x_rates, self.x_modes = axis(x)
        y_rates, self.y_modes = axis(y)
        z_rates, self.z_modes = axis(np.full(nz, dz), film / conductivity)
        rates = x_rates[:, None, None] + y_rates[None, :, None] + z_rates
        self.inverse = 1 / (1 + tau * conductivity / capacity * rates)
        initial = np.full(self.inverse.shape, INITIAL_K - COOLANT_K)
        self.state = self.to_modes(initial)
        # 대류가 있는 판은 윗면, 전지는 아랫면을 통해 접촉한다.
        self.face = self.z_modes[-1 if film else 0]
        self.load = tau / self.capacity_per_area * self.face
        self.response = self.inverse @ (self.face * self.load)

    def xy(self, field):
        return self.x_modes.T @ field @ self.y_modes

    def back(self, modes):
        return self.x_modes @ modes @ self.y_modes.T

    def to_modes(self, temperature):
        weighted = temperature * self.sqrt_area[..., None]
        planes = np.moveaxis(weighted @ self.z_modes, -1, 0)
        return np.moveaxis(self.xy(planes), 0, -1)

    def field(self):
        planes = np.moveaxis(self.state @ self.z_modes.T, -1, 0)
        weighted = np.moveaxis(self.back(planes), 0, -1)
        return weighted / self.sqrt_area[..., None]

    def contact_temperature(self, modes):
        return self.back(modes @ self.face)

    def heat(self, field):
        return self.capacity_per_area * np.sum(field * self.sqrt_area[..., None] ** 2)


def top_temperatures(cells):
    """단열면에서 법선 기울기가 0이므로 T면 = (9T첫째 − T둘째)/8로 복원한다."""
    top = (9 * cells[..., -1] - cells[..., -2]) / 8
    # 윗면의 모서리와 꼭짓점에도 같은 조건을 쓴다.
    for dimension in (1, 2):
        values = np.moveaxis(top, dimension, 0)
        left = (9 * values[:1] - values[1:2]) / 8
        right = (9 * values[-1:] - values[-2:-1]) / 8
        top = np.moveaxis(np.concatenate((left, values, right)), 0, dimension)
    return top


def direct_check(x, y, dz, patches, dt):
    """가장 거친 격자에서 물리 공간 전체 열회로를 별도로 조립하고 희소 LU로 푼다."""
    ids = []
    capacities = []
    sources = []
    edges = []
    start = 0
    for number in range(len(CELLS) + 1):
        if number == 0:
            width, depth = x, y
            height, conductivity, capacity = 0.008, PLATE_K, PLATE_RHO_C
        else:
            column, row = patches[number - 1]
            width, depth = x[column], y[row]
            height, conductivity, capacity = 0.048, CELL_K, CELL_RHO_C
        lengths = (width, depth, np.full(round(height / dz), dz))
        volume = width[:, None, None] * depth[None, :, None] * lengths[2]
        indices = np.arange(start, start + volume.size).reshape(volume.shape)
        ids.append(indices)
        start += volume.size
        capacities.append(capacity * volume.ravel())
        power = OHMS[number - 1] if number else 0.0
        sources.append(volume.ravel() / volume.sum() * power)
        for dimension, spacing in enumerate(lengths):
            rows = np.moveaxis(indices, dimension, 0)
            area = np.moveaxis(volume, dimension, 0)[0] / spacing[0]
            distance = (spacing[1:] + spacing[:-1]) / 2
            conductance = conductivity * area / distance[:, None, None]
            edges.append((rows[:-1], rows[1:], conductance))
        if number:
            area = volume[:, :, 0] / dz
            resistance = dz / (2 * CELL_K) + 1 / 1200 + dz / (2 * PLATE_K)
            edges.append((indices[:, :, 0], ids[0][patches[number - 1]][:, :, -1],
                          area / resistance))
    first, second, conductance = [np.concatenate([edge[k].ravel() for edge in edges]) for k in range(3)]
    values = np.r_[conductance, conductance, -conductance, -conductance]
    rows = np.r_[first, second, first, second]
    columns = np.r_[first, second, second, first]
    stiffness = coo_matrix((values, (rows, columns)), shape=(start, start)).tocsc()
    losses = np.zeros(start)
    losses[ids[0][:, :, 0]] = np.outer(x, y) / (1 / 350 + dz / (2 * PLATE_K))
    mass = diags(np.concatenate(capacities) / dt)
    half = (stiffness + diags(losses)) * 0.5
    solve = splu((mass + half).tocsc()).solve
    return solve, mass - half, np.concatenate(sources), np.full(start, INITIAL_K - COOLANT_K)


def contact_flux(multiply, rhs, previous):
    """양쪽 접촉 온도가 일관되도록 접촉 유속을 공액기울기법으로 구한다."""
    flux = previous.copy()
    residual = rhs - multiply(flux)
    direction = residual.copy()
    norm2 = np.sum(residual * residual)
    for _ in range(50):
        if norm2 < 1e-23:
            return flux
        product = multiply(direction)
        alpha = norm2 / np.sum(direction * product)
        flux += alpha * direction
        residual -= alpha * product
        updated = np.sum(residual * residual)
        direction = residual + updated / norm2 * direction
        norm2 = updated
    raise ArithmeticError("접촉 열유속이 수렴하지 않았습니다.")

def solve_reference(path, refinement, dt):
    """판 바닥에서만 대류가 있는 5셀 예제를 600 s까지 풀고 단계별 값을 기록한다."""
    if refinement not in (1, 2, 4) or dt not in (2, 1, 0.5, 0.25, 0.125):
        raise ValueError("지원하는 격자와 시간 간격을 확인하세요.")
    if abs(np.trapezoid(CURRENT_SQUARED, TIMES_S) * sum(OHMS) - 1524.48) > 1e-9:
        raise ArithmeticError("1D 발열 적분이 맞지 않습니다.")
    nx, ny = 7 * refinement, 6 * refinement
    dz = 0.004 / refinement
    gap = np.full(refinement, dz)
    # 매 34 mm에 4 mm 여백, 26 mm 전지, 4 mm 여백이 있다.
    x = np.tile(np.r_[gap, np.full(nx, 0.026 / nx), gap], 3)
    y = np.full(16 * refinement, dz)
    patches = []
    for column, row in SLOTS:
        first = (column - 1) * 9 * refinement + refinement
        second = (row - 1) * 8 * refinement + refinement
        patches.append((slice(first, first + nx), slice(second, second + ny)))
    tau = dt / 2
    film = 1 / (1 / 350 + dz / (2 * PLATE_K))
    contact = 1 / (1 / 1200 + dz / (2 * CELL_K) + dz / (2 * PLATE_K))
    plate = Block(x, y, 2 * refinement, dz, PLATE_K, PLATE_RHO_C, tau, film)
    cell = Block(x[patches[0][0]], y[:ny], 12 * refinement, dz, CELL_K, CELL_RHO_C, tau)
    cell.state = np.repeat(cell.state[None], len(CELLS), axis=0)
    uniform = cell.state / (INITIAL_K - COOLANT_K)
    power = uniform * OHMS[:, None, None, None] / (CELL_RHO_C * 0.026 * 0.024 * 0.048)

    def gather(values):
        return np.stack([values[patch] for patch in patches])

    def scatter(flow):
        distributed = np.zeros_like(plate.sqrt_area)
        for patch, values in zip(patches, flow, strict=True):
            distributed[patch] = values
        return distributed

    def coupling(flow):
        cell_change = cell.back(cell.response * cell.xy(flow))
        plate_change = plate.back(plate.response * plate.xy(scatter(flow)))
        return flow + contact * (cell_change + gather(plate_change))

    def outlet(field):
        return film * np.sum(field[:, :, 0] * plate.sqrt_area ** 2)

    def centers(field):
        middle = 6 * refinement
        center = field[:, (nx - 1) // 2:nx // 2 + 1, ny // 2 - 1:ny // 2 + 1, middle - 1:middle + 1]
        return center.mean((1, 2, 3))

    plate_field, cell_field = plate.field(), cell.field()
    initial_heat = plate.heat(plate_field) + cell.heat(cell_field)
    initial_capacity = PLATE_RHO_C * 0.102 * 0.064 * 0.008 + 5 * CELL_RHO_C * 0.026 * 0.024 * 0.048
    if abs(initial_heat - (INITIAL_K - COOLANT_K) * initial_capacity) > 1e-7:
        raise ArithmeticError("초기 열용량이 부피와 맞지 않습니다.")
    if refinement == 1:
        direct, previous_matrix, source, reference = direct_check(x, y, dz, patches, dt)
    cooling = outlet(plate_field)
    flux = np.zeros_like(cell_field[..., 0])
    generated = released = maximum_error = drift = 0.0
    hottest = (INITIAL_K, 0.0, "")
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("time_s", *CELLS, "volume_max_K", "top_max_K", "plate_max_K",
                         "input_J", "cooling_J", "stored_J", "balance_J"))
        writer.writerow((0.0, *([INITIAL_K] * 8), 0.0, 0.0, 0.0, 0.0))
        for step in range(1, round(600 / dt) + 1):
            time_s = step * dt
            current_squared = np.interp(time_s - tau, TIMES_S, CURRENT_SQUARED)
            plate_free = plate.inverse * plate.state
            cell_free = cell.inverse * (cell.state + tau * current_squared * power)
            difference = cell.contact_temperature(cell_free) - gather(plate.contact_temperature(plate_free))
            # flux는 면적의 제곱근을 곱한 평균 열유속이다. 양수이면 전지에서 판으로 흐른다.
            flux = contact_flux(coupling, contact * difference, flux)
            plate_load = plate.xy(scatter(flux))[..., None] * plate.load
            cell_load = cell.xy(flux)[..., None] * cell.load
            plate.state = 2 * (plate_free + plate.inverse * plate_load) - plate.state
            cell.state = 2 * (cell_free - cell.inverse * cell_load) - cell.state
            plate_field, cell_field = plate.field(), cell.field()
            if refinement == 1:
                reference = direct(previous_matrix @ reference + current_squared * source)
                gap = np.abs(reference - np.r_[plate_field.ravel(), cell_field.ravel()])
                maximum_error = max(maximum_error, gap.max())
            generated += dt * current_squared * sum(OHMS)
            new_cooling = outlet(plate_field)
            released += tau * (cooling + new_cooling)
            cooling = new_cooling
            stored = plate.heat(plate_field) + cell.heat(cell_field) - initial_heat
            balance = generated - released - stored
            drift = max(drift, abs(balance))
            top = top_temperatures(cell_field)
            high = cell_field.max()
            if plate_field.max() > high + 1e-7 or not np.isfinite(high + balance + top.max()):
                raise ArithmeticError("온도와 열수지에 이상이 있습니다.")
            if top.max() + COOLANT_K > hottest[0]:
                index = np.unravel_index(top.argmax(), top.shape)[0]
                hottest = (float(top.max() + COOLANT_K), time_s, CELLS[index])
            writer.writerow((time_s, *(centers(cell_field) + COOLANT_K), high + COOLANT_K,
                             top.max() + COOLANT_K, plate_field.max() + COOLANT_K,
                             generated, released, stored, balance))
    if maximum_error >= 1e-7 or drift >= 1e-6 or hottest[2] != "셀-05":
        raise ArithmeticError("희소 직접해와의 차이, 열수지 또는 가장 뜨거운 전지가 맞지 않습니다.")
    print(path.name, "격자 수", plate_field.size + cell_field.size, "상면 최고 K, 시각 s, 셀", hottest,
          "최대 열수지 차이 J", float(drift), "직접해 차이 K", float(maximum_error) if refinement == 1 else "미실시")


def main():
    parser = argparse.ArgumentParser(description="편집한 5셀 예제의 독립 유한체적 검산")
    parser.add_argument("output", type=Path, help="새 출력 폴더")
    parser.add_argument("--all", action="store_true", help="시간 간격까지 바꿔 13번 계산")
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=False)
    for refinement in (1, 2, 4):
        steps = [2.0, 1.0, 0.5, 0.25] if options.all else [0.25]
        if options.all and refinement == 4:
            steps.append(0.125)
        for dt in steps:
            target = options.output / f"ref-{4 // refinement}mm-{dt:g}s.csv"
            solve_reference(target, refinement, dt)


if __name__ == "__main__":
    main()
