"""편집한 5셀 모듈의 Nuri 이력과 별도 유한체적 계산을 같은 시각, 같은 위치에서 비교한다."""

import argparse
import csv
from pathlib import Path
import tomllib

import numpy as np

from reference_drive5 import CELLS, SLOTS, OHMS, TIMES_S, CURRENT_SQUARED


def check(condition, message):
    if not condition:
        raise ValueError(message)


def close(value, expected, message):
    actual = np.asarray(value, dtype=float)
    reference = np.asarray(expected, dtype=float)
    check(actual.shape == reference.shape and np.allclose(actual, reference, rtol=2e-10, atol=1e-11), message)


def validate_case(case):
    """같은 전류, 발열, 형상, 배치, 경계조건을 비교하는지 확인한다."""
    check(case["case"]["solver"] == "heat3d_transient", "시간에 따른 열전도 입력이 아닙니다.")
    time = case["time"]
    close([time["initial_temperature"], time["end_time"]], [298.15, 600], "시작 온도 또는 해석 시간이 다릅니다.")
    check(len(case["boundary"]) == 1, "냉각판 바닥 이외의 경계 조건이 있습니다.")
    boundary = case["boundary"][0]
    check((boundary["kind"], boundary["part"]) == ("convection", "plate"), "냉각판의 대류 조건이 없습니다.")
    close([boundary["ambient"], boundary["h"]], [293.15, 350], "대류 조건이 다릅니다.")
    check(boundary["region"]["type"] == "box", "냉각 구역 형상이 다릅니다.")
    close(boundary["region"]["center"], [0.051, 0.032, -0.004], "냉각 구역 위치가 다릅니다.")
    close(boundary["region"]["size"], [0.204, 0.128, 0.0080000001], "냉각 구역 크기가 다릅니다.")
    check(len(case["contact"]) == 5 and len(case["probe"]) == 5, "접촉면 또는 관측점 수가 다릅니다.")
    contacts = {tuple(pair["parts"]): pair["conductance"] for pair in case["contact"]}
    probes = {item["part"]: item["point"] for item in case["probe"]}
    check(contacts == {(cell, "plate"): 1200 for cell in CELLS}, "접촉 열저항 또는 연결이 다릅니다.")
    parts = {item["name"]: item for item in case["part"]}
    check(len(case["part"]) == 6 and set(parts) == {*CELLS, "plate"}, "부품 이름 또는 개수가 다릅니다.")
    for name, part in parts.items():
        shapes = part["geometry"]["shapes"]
        check(len(shapes) == 1 and shapes[0]["type"] == "box", "직육면체가 아닙니다.")
        shape = shapes[0]
        material = part["material"]
        if name == "plate":
            size = [0.102, 0.064, 0.008]
            position = [0.051, 0.032, 0.004]
            properties = [160, 2700, 900]
            close(part["source"]["volumetric"], 0.0, "판에 별도 열원이 있습니다.")
        else:
            number = CELLS.index(name)
            column, row = SLOTS[number]
            position = [(column - 0.5) * 0.034, (row - 0.5) * 0.032, 0.032]
            size = [0.026, 0.024, 0.048]
            properties = [2.4, 2400, 900]
            close(probes[name], position, f"{name}의 관측점이 다릅니다.")
            profile = part["source"]["time_profile"]
            check(profile["type"] == "table", "시간표로 정한 열원이 아닙니다.")
            close(profile["times"], TIMES_S, "발열의 기록 시각이 다릅니다.")
            power = part["source"]["volumetric"] * np.prod(size) * np.asarray(profile["factors"])
            close(power, OHMS[number] * CURRENT_SQUARED, f"{name}의 1D 발열이 다릅니다.")
        close(shape["size"], size, f"{name}의 크기가 다릅니다.")
        close(shape["center"], position, f"{name}의 위치가 다릅니다.")
        actual = [material[key] for key in ("conductivity", "density", "specific_heat")]
        close(actual, properties, f"{name}의 물성이 다릅니다.")


def records(path):
    """열 이름과 시각이 중복되거나 숫자가 빠진 이력을 거절한다."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        header = next(csv.reader(stream))
        check(header and header[0] == "time_s" and len(set(header)) == len(header), "열 제목이 잘못됐습니다.")
        history = {}
        last = -1.0
        for values in csv.reader(stream):
            check(len(values) == len(header), "열 개수가 맞지 않습니다.")
            data = np.asarray(values, dtype=float)
            check(np.all(np.isfinite(data)), "유한하지 않은 값입니다.")
            t = float(data[0])
            check(last < t <= 600 and t >= 0, "시각이 중복되거나 순서와 범위가 잘못됐습니다.")
            history[t] = dict(zip(header, data, strict=True))
            last = t
    check(set(TIMES_S).issubset(history), "10초마다 있는 공통 시각에 빠진 값이 있습니다.")
    return history


def compare(folder, reference_file):
    """셀 5개와 공통 시각 61개로 비교한다. 추가로 저장한 정점은 최고 온도 비교에만 쓴다."""
    with (folder / "case.toml").open("rb") as file:
        validate_case(tomllib.load(file))
    nuri = records(folder / "history.csv")
    reference = records(reference_file)
    # 독립 계산은 일정한 시간 간격으로 모든 단계를 저장한다.
    times = np.asarray(list(reference))
    dt = float(times[1] - times[0])
    check(dt in (2, 1, 0.5, 0.25, 0.125) and np.all(np.diff(times) == dt), "독립 계산의 시각이 불완전합니다.")
    fields = ("time_s", *CELLS, "volume_max_K", "top_max_K", "plate_max_K",
              "input_J", "cooling_J", "stored_J", "balance_J")
    series = np.asarray([[row[key] for key in fields] for row in reference.values()])
    close(series[0, 1:9], np.full(8, 298.15), "독립 계산의 초기 온도가 다릅니다.")
    close(series[0, 9:], np.zeros(4), "독립 계산의 초기 열량이 다릅니다.")
    watts = np.interp(times, TIMES_S, CURRENT_SQUARED) * sum(OHMS)
    joules = np.r_[0, np.cumsum(0.5 * dt * (watts[1:] + watts[:-1]))]
    close(series[:, 9], joules, "독립 계산의 발열 이력이 다릅니다.")
    check(np.max(abs(series[:, 12])) < 1e-6, "독립 계산 열수지 이상")
    close(series[:, 9] - series[:, 10] - series[:, 11], series[:, 12], "독립 계산 열수지 기록이 다릅니다.")
    check(np.all(series[:, 1:6].max(axis=1) <= series[:, 6] + 1e-7), "독립 계산의 최댓값이 틀립니다.")
    check(np.all(series[:, 8] <= series[:, 6] + 1e-7), "냉각판 온도가 전지의 최고 온도보다 높습니다.")
    check(np.all(series[:, 6] <= series[:, 7] + 1e-7), "윗면 온도가 체적 최고 온도보다 낮습니다.")
    for rows in (nuri, reference):
        close(rows[600]["input_J"], 1524.48, "누적 발열이 다릅니다.")
    for i, name in enumerate(CELLS):
        watts = [nuri[t][name + "_heat_W"] for t in TIMES_S]
        amps = [nuri[t][name + "_current_A"] for t in TIMES_S]
        close(watts, OHMS[i] * CURRENT_SQUARED, "셀 발열이 다릅니다.")
        close(amps, -np.sqrt(CURRENT_SQUARED), "전류가 다릅니다.")
    for row in nuri.values():
        close(row["input_J"] - row["stored_J"] - row["cooling_J"], row["balance_J"], "Nuri 열수지 기록이 다릅니다.")
        peaks = [row[name + "_peak_K"] for name in (*CELLS, "plate")]
        centers = [row[name + "_center_K"] for name in (*CELLS, "plate")]
        check(np.all(np.asarray(centers) <= np.asarray(peaks) + 1e-7), "중심 온도가 최댓값을 초과합니다.")
        close(row["maximum_K"], max(peaks), "최고 온도가 부품별 이력과 맞지 않습니다.")
    output = []
    for t in TIMES_S:
        for name in CELLS:
            actual = nuri[t][name + "_center_K"]
            expected = reference[t][name]
            output.append((int(t), name, actual, expected, actual - expected))
    hottest_nuri = max(nuri.values(), key=lambda row: row["maximum_K"])
    hottest_ref = max(reference.values(), key=lambda row: row["top_max_K"])
    winner = max(CELLS, key=lambda name: hottest_nuri[name + "_peak_K"])
    check(winner == "셀-05", "가장 뜨거운 셀의 이름이 다릅니다.")
    biggest = max(output, key=lambda row: abs(row[-1]))
    print("중심 온도 최대 차이 K, 시각 s, 셀", float(abs(biggest[-1])), biggest[0], biggest[1])
    print("중심 온도 평균 절대 차이 K", float(np.mean([abs(row[-1]) for row in output])))
    print("Nuri 최고 K, 시각 s", float(hottest_nuri["maximum_K"]), float(hottest_nuri["time_s"]))
    print("유한체적 윗면 최고 K, 시각 s", float(hottest_ref["top_max_K"]), float(hottest_ref["time_s"]))
    print("끝 저장열 차이 J", float(nuri[600]["stored_J"] - reference[600]["stored_J"]))
    return output


def main():
    parser = argparse.ArgumentParser(description="편집한 5셀 모듈 전용 비교")
    parser.add_argument("folder", type=Path, help="case.toml과 history.csv가 함께 있는 Nuri 결과 폴더")
    parser.add_argument("reference", type=Path, help="독립 계산의 온도 이력 CSV")
    parser.add_argument("output", type=Path, help="새 비교표 CSV")
    args = parser.parse_args()
    rows = compare(args.folder, args.reference)
    with args.output.open("x", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("time_s", "cell", "nuri_K", "reference_K", "nuri_minus_reference_K"))
        writer.writerows(rows)


if __name__ == "__main__":
    main()
