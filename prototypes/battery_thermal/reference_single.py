"""single6h.toml의 한 셀을 유한체적으로 검산한다. 별도 실행에 NumPy와 SciPy가 필요하다.

실행 예시는 python reference_single.py 새폴더 이다. --power로 time_s,input_W 두 열의
6시간 발열표를 선택할 수 있다. Nuri의 행렬이나 계산 온도는 입력으로 쓰지 않는다.
"""

import argparse
from pathlib import Path

import numpy as np
from scipy.linalg import eigh


def power_samples(path):
    """전류 제곱에 6 mΩ을 곱하거나 주어진 발열을 읽고, P(t)를 선형으로 잇는다."""
    if path is None:
        times = np.arange(0, 21601, 12)
        current = np.interp(times % 5400, [0, 600, 2400, 3000, 4800, 5400], [0, -9, -9, 9, 9, 0])
        power = 0.006 * current**2
    else:
        with path.open(encoding="utf-8-sig") as source:
            if source.readline().strip() != "time_s,input_W":
                raise ValueError("발열표에는 time_s,input_W 두 열이 필요합니다.")
            table = np.loadtxt(source, delimiter=",", ndmin=2)
        if table.shape[1] != 2 or len(table) < 2 or not np.isfinite(table).all():
            raise ValueError("두 열에 유한한 발열 표본을 넣으세요.")
        times, power = table.T
        if times[0] != 0 or times[-1] != 21600 or np.any(np.diff(times) <= 0):
            raise ValueError("시간은 0초에서 21,600초까지 증가해야 합니다.")
        if np.any(times != np.floor(times)) or np.any(power < 0):
            raise ValueError("표본 시각은 정수 초, 발열은 0 W 이상이어야 합니다.")
    return np.interp(np.arange(21601), times, power)


def position(x, y, z):
    # 단면의 중앙 두 면과 대각선에 대한 반사 대칭을 이용한다.
    return max(x, y), min(x, y), z


def operators(mm):
    """ρcV dT/dt + Σ G(T − T옆) = P를 체적마다 조립한다."""
    if mm not in (1, 2, 4):
        raise ValueError("격자 간격은 1, 2, 4 mm 중 하나입니다.")
    width_m = mm / 1000
    plate_end = 8 // mm
    top = 56 // mm
    half_cell = 12 // mm
    half_plate = 16 // mm
    cells = []
    for z in range(top):
        side = half_plate if z < plate_end else half_cell
        cells.extend((x, y, z) for x in range(side) for y in range(side))
    keys = sorted({position(*cell) for cell in cells})
    index = {key: i for i, key in enumerate(keys)}
    matrix = np.zeros((len(keys), len(keys)), order="F")
    capacity = np.zeros(len(keys))
    load = np.zeros(len(keys))
    cooling = np.zeros(len(keys))

    def conductivity(z):
        return 160.0 if z < plate_end else 2.4

    # 1/4 영역의 모든 면을 한 번씩 더한다. x와 y만 뒤바뀐 두 칸은 같은 미지수를 쓴다.
    for x, y, z in cells:
        i = index[position(x, y, z)]
        if z < plate_end:
            capacity[i] += 2700 * 900 * width_m**3
        else:
            fraction = width_m**3 / (0.024**2 * 0.048)
            capacity[i] += 100.0 * fraction
            load[i] += fraction
        if z == 0:
            cooling[i] += width_m**2 / (1 / 350.0 + width_m / (2 * 160.0))
        for dx, dy, dz in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            neighbor = position(x + dx, y + dy, z + dz)
            if neighbor not in index:
                continue
            other = index[neighbor]
            if other == i:
                continue
            resistance = 0.5 * width_m * (1 / conductivity(z) + 1 / conductivity(z + dz))
            if z == plate_end - 1 and dz == 1:
                resistance += 1 / 1200.0
            conductance = width_m**2 / resistance
            matrix[i, i] += conductance
            matrix[other, other] += conductance
            matrix[i, other] -= conductance
            matrix[other, i] -= conductance

    np.testing.assert_allclose(load.sum() * 4, 1.0, atol=1e-12, rtol=0)
    expected = 100.0 + 0.032**2 * 0.008 * 2700 * 900
    np.testing.assert_allclose(capacity.sum() * 4, expected, atol=1e-10, rtol=0)
    if np.max(abs(matrix.sum(axis=0))) > 1e-10:
        raise ArithmeticError("내부 열전달이 상쇄되지 않습니다.")
    matrix.flat[::len(keys) + 1] += cooling
    scale = 1 / np.sqrt(capacity)
    matrix *= scale[:, None]
    matrix *= scale[None, :]
    rates, vectors = eigh(matrix, overwrite_a=True, driver="evd")
    if rates[0] <= 0:
        raise ArithmeticError("냉각판 열전도 행렬이 양의 정부호가 아닙니다.")
    source = vectors.T @ (load * scale)
    sink = vectors.T @ (4 * cooling * scale)
    stored = vectors.T @ (4 * np.sqrt(capacity))

    def probe(x, y, z):
        i = index[position(x, y, z)]
        return vectors[i] * scale[i]

    # 단열 상면의 모서리와 중앙을 이차 외삽한다. 온도의 기울기는 경계에서 0이다.
    edge = np.zeros(len(keys))
    axis = np.zeros(len(keys))
    weights = ((0, 9 / 8), (1, -1 / 8))
    for x, x_weight in weights:
        for y, y_weight in weights:
            for z, z_weight in weights:
                weight = x_weight * y_weight * z_weight
                edge += weight * probe(half_cell - 1 - x, half_cell - 1 - y, top - 1 - z)
                axis += weight * probe(x, y, top - 1 - z)
    middle = plate_end + 24 // mm
    center = 0.5 * (probe(0, 0, middle - 1) + probe(0, 0, middle))
    return rates, source, np.stack((center, edge, axis, stored, sink))


def solve(mm, power):
    """모드 방정식 y′ = −λy + bP(t)의 해와 방열량을 1초 구간마다 해석적으로 적분한다."""
    rates, source, probes = operators(mm)
    decay = np.exp(-rates)
    integral = -np.expm1(-rates) / rates
    ramp = (1.0 - integral) / rates
    mode = np.zeros(len(rates))
    generated = 0.0
    released = 0.0
    output = []
    for i, current_W in enumerate(power):
        if i > 0:
            previous_W = power[i - 1]
            slope = current_W - previous_W
            applied = 0.5 * (previous_W + current_W)
            step = source * (integral * previous_W + ramp * slope)
            summed = integral * mode + (applied * source - step) / rates
            released += probes[-1] @ summed
            generated += applied
            mode = decay * mode + step
        center, edge, axis, storage, cooling = probes @ mode
        output.append((i, center + 298.15, edge + 298.15, axis + 298.15, storage,
                       cooling, generated, released, generated - released - storage))
    data = np.array(output)
    if not np.isfinite(data).all() or np.max(abs(data[:, -1])) > 1e-3:
        raise ArithmeticError("온도 또는 누적 열수지를 확인하세요.")
    return data


def main():
    parser = argparse.ArgumentParser(description="단일 셀의 독립 유한체적 계산")
    parser.add_argument("output", type=Path, help="새 출력 폴더")
    parser.add_argument("--power", type=Path, help="time_s,input_W 발열표")
    args = parser.parse_args()
    power = power_samples(args.power)
    args.output.mkdir(parents=True, exist_ok=False)
    header = "time_s,center_K,edge_K,axis_K,stored_J,cooling_W,input_J,cooling_J,balance_J"
    for mm in (4, 2, 1):
        data = solve(mm, power)
        peak = data[:, 2:4].max(axis=1)
        print(mm, "mm 상면 최고 표본 °C", peak.max() - 273.15, "시각 s", int(peak.argmax()),
              "최대 열수지 차이 J", abs(data[:, -1]).max(), flush=True)
        np.savetxt(args.output / f"ref-{mm}mm.csv", data, delimiter=",", header=header, comments="")


if __name__ == "__main__":
    main()
