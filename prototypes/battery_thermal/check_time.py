"""합성 drive4 예제의 시간별 발열을 별도 유한체적법과 Crank–Nicolson 적분으로 검산한다."""
import argparse
import csv
import json
from pathlib import Path
import tomllib
import numpy as np
from scipy.sparse import diags
from scipy.sparse.linalg import splu
from check_flux import control_volumes


def solve_reference(folder, spacing_m, subdivisions):
    # 검증 대상의 3D 입력과 행렬을 읽지 않는다. 전류는 합성 부하의 정의에서 계산한다.
    data = tomllib.loads((folder / "module.toml").read_text(encoding="utf-8"))
    system = control_volumes(data, spacing_m)
    if system.matrix.shape[0] > 20_000:
        raise ValueError("직접 분해는 4 mm와 2 mm 비교에만 씁니다.")
    capacity = np.where(system.labels == 0, 2700.0 * 900.0, 2400.0 * 900.0) * spacing_m**3
    times = np.linspace(0.0, 600.0, 121)
    current = np.interp(times, (0, 60, 240, 300, 600), (0, -12, -12, 0, 0))
    scales = (current / 12.0)**2
    # 1D가 저장하는 5초 간격의 열원 사이를 선형 보간한다.
    dt = 5.0 / subdivisions
    mass = diags(capacity)
    left = splu((mass + 0.5*dt*system.matrix).tocsc())
    right = (mass - 0.5*dt*system.matrix).tocsr()
    rise = np.zeros_like(capacity)
    target = np.flatnonzero(system.labels == 3).reshape(system.dimensions)
    center = target[tuple(slice((n-1)//2, n//2+1) for n in target.shape)].ravel()
    released = 0.0
    stored = 0.0
    generated = 0.0
    balance = []
    rows = []
    for index, t in enumerate(times):
        if index:
            for step in range(subdivisions):
                scale = scales[index-1] + (scales[index]-scales[index-1]) * (step+0.5) / subdivisions
                before = float(system.film @ rise[system.bottom])
                rise = left.solve(right @ rise + dt * scale * system.rhs)
                after = float(system.film @ rise[system.bottom])
                released += dt * 0.5 * (before + after)
                generated += dt * scale * system.rhs.sum()
        stored = float(capacity @ rise)
        balance.append(abs(generated-released-stored))
        top = (9*rise[target[-1]] - rise[target[-2]]) / 8
        rows.append(dict(time_s=float(t), C03_center_K=float(rise[center].mean()+298.15),
                         C03_peak_K=float(top.max()+298.15), stored_J=stored, cooling_J=released))
    if not max(balance) < 1e-6 or not abs(generated - 1077.8) < 1e-7:
        raise RuntimeError("유한체적법 에너지 검산 실패")
    return dict(step_m=spacing_m, dt_s=dt, nodes=len(rise), max_balance_J=max(balance),
                heat_J=float(generated), rows=rows)


def compare(result, history):
    with history.open(encoding="utf-8", newline="") as stream:
        rows = {round(float(r["time_s"]), 9):r for r in csv.DictReader(stream)}
    keys = ("C03_center_K", "C03_peak_K", "stored_J", "cooling_J")
    errors = {key:[] for key in keys}
    for entry in result["rows"]:
        row = rows[entry["time_s"]]
        for key in keys:
            errors[key].append(abs(entry[key]-float(row[key])))
    return {key:max(values) for key, values in errors.items()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", type=float, choices=(0.002, 0.004), default=0.004)
    parser.add_argument("--substeps", type=int, choices=(1, 2, 4, 8, 16), default=4)
    parser.add_argument("--history", type=Path)
    args = parser.parse_args()
    data = solve_reference(Path(__file__).resolve().parent, args.size, args.substeps)
    if args.history:
        data["max_delta"] = compare(data, args.history)
    print({key:value for key, value in data.items() if key != "rows"})
    print("최고 시각", max(data["rows"], key=lambda row:row["C03_peak_K"]))
    print("끝 시각", data["rows"][-1])
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
