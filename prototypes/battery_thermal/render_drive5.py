"""Nuri 5셀 열전도와 독립 계산을 동일 위치에서 비교하는 오프라인 화면을 만든다."""

import argparse
import json
from pathlib import Path
import tomllib

from compare_drive5 import check, compare, records
from reference_drive5 import CELLS, TIMES_S


def series(history, suffix):
    """온도 차이를 보기 위해 10초마다 저장된 셀 중심의 K를 °C로 바꾼다."""
    return [[round(float(history[t][name + suffix]) - 273.15, 10) for name in CELLS] for t in TIMES_S]


def candidate(folder, path, mm, dt, plate_cells):
    compare(folder, path)
    with (folder / "case.toml").open("rb") as file:
        case = tomllib.load(file)
    check(case["time"]["time_step"] == dt, "Nuri의 계산 시간 간격이 다릅니다.")
    for part in case["part"]:
        mesh = part["mesh"]
        count = plate_cells if part["name"] == "plate" else 48 // mm
        check(mesh["root_cells"] == count and mesh["max_level"] == 0, "격자 간격을 확인하세요.")
    history = records(folder / "history.csv")
    peak = max(history.values(), key=lambda row: row["maximum_K"])
    return {
        "mm": mm,
        "dt": dt,
        "c": series(history, "_center_K"),
        "hot": [float(peak["maximum_K"]) - 273.15, float(peak["time_s"])],
        "input_W": [float(history[t]["input_W"]) for t in TIMES_S],
    }


def render(path, folders, target):
    """1 mm 유한체적 결과와 네 가지 Nuri 격자 및 시간 간격을 대조한다."""
    reference = records(path)
    check(path.name == "ref-1mm-0.25s.csv" and len(reference) == 2401, "1 mm, 0.25초의 독립 계산이 필요합니다.")
    peak = max(reference.values(), key=lambda row: row["top_max_K"])
    settings = [(2, 1.25, 51), (3, 1.25, 34), (4, 1.25, 26), (4, 5, 26)]
    runs = [candidate(folder, path, *part) for folder, part in zip(folders, settings, strict=True)]
    data = {
        "cells": CELLS,
        "refs": series(reference, ""),
        "peak": [float(peak["top_max_K"]) - 273.15, float(peak["time_s"])],
        "candidate": runs,
    }
    # 고정한 셀 이름과 유한한 숫자만 담는다. 입력 경로나 회로 정보는 포함하지 않는다.
    content = json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    page = Path(__file__).with_name("compare_drive5.html.in").read_text(encoding="utf-8")
    check(page.count("__DATA__") == 1, "비교 화면의 입력 위치를 확인하세요.")
    with target.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write(page.replace("__DATA__", content.replace("<", "\\u003c")))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="합성 5셀 계산의 오프라인 대조 화면")
    parser.add_argument("reference", type=Path)
    parser.add_argument("folders", type=Path, nargs=4, help="2, 3, 4 mm 및 4 mm 배포 예제 결과 폴더")
    parser.add_argument("output", type=Path, help="새 HTML 경로")
    args = parser.parse_args()
    render(args.reference, args.folders, args.output)
