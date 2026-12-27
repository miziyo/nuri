"""같은 방법으로 반복한 GPU, 격자와 응답 계산을 요약한다. 준비 실행은 제외한다."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median


def gpu_summary(paths):
    """같은 행렬별 중앙 시간과 반복 중 최대 오차를 구한다."""
    runs = [json.loads(item.read_text(encoding="utf-8")) for item in paths]
    if len(runs) != 5 or len({(run["gpu"], run["driver"]) for run in runs}) != 1:
        raise ValueError("같은 장치와 드라이버로 계산한 GPU 비교 파일 5개를 지정하세요.")
    cases = defaultdict(list)
    for run in runs:
        if sorted(row["case"] for row in run["cases"]) != ["h0.001", "h0.002", "h0.004"]:
            raise ValueError("1, 2, 4 mm의 결과가 각각 하나씩 필요합니다.")
        for row in run["cases"]:
            cases[row["case"]].append(row)
    report = {}
    for name, rows in cases.items():
        if len({(row["nodes"], row["nnz"]) for row in rows}) != 1:
            raise ValueError("행렬 크기가 일치하지 않습니다.")
        stats = {key: median(float(r[key]) for r in rows) for key in rows[0] if key != "case"}
        for key in ("gpu_delta_K", "gpu_residual", "cpu_delta_K", "cpu_residual", "cpu_gpu_delta_K", "matvec_relative"):
            stats[key] = max(r[key] for r in rows)
        stats["cg_gain"] = stats["cpu_cg_s"] / stats["gpu_cg_s"]
        stats["mv_gain"] = stats["cpu_matvec_s"] / stats["gpu_resident_s"]
        stats["moved_gain"] = stats["cpu_matvec_s"] / stats["gpu_copied_s"]
        report[name] = stats
    return report


def mesh_summary(paths):
    """단일 스레드와 비교할 때 예열한 0번 시료를 제외한다."""
    report = []
    for path, cells, repeats in zip(paths, (4, 96), (5, 3), strict=True):
        with path.open(encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        if any(int(row["cells"]) != cells for row in rows):
            raise ValueError("4셀, 96셀 순서로 자료를 지정하세요.")
        for mode in ("tri", "quad"):
            for workers in (1, 2, 4, 6):
                selected = [row for row in rows if row["mode"] == mode and int(row["workers"]) == workers
                            and int(row["sample"]) > 0]
                if sorted(int(row["sample"]) for row in selected) != list(range(1, repeats + 1)):
                    raise ValueError("반복 번호가 없거나 겹칩니다.")
                duration = median(float(row["seconds"]) for row in selected)
                if workers == 1:
                    reference_s = duration
                report.append(dict(mode=mode, n=cells, workers=workers, seconds=duration,
                                   ratio=reference_s / duration,
                                   minimum=min(float(r["min_sicn"]) for r in selected),
                                   p05=min(float(r["p05_sicn"]) for r in selected),
                                   tri=int(selected[0]["tri"]), quad=int(selected[0]["quad"]),
                                   counts=sorted({int(r["tri"]) + int(r["quad"]) for r in selected}),
                                   areaError=max(float(r["area_error"]) for r in selected)))
    return report


def response_summary(paths):
    """세 번의 네 열원 풀이와 네 가지 발열 조건에서 얻은 값을 요약한다."""
    if len(paths) != 1:
        raise ValueError("test_response.jl의 GPU 실행 로그 한 개를 지정하세요.")
    timings = defaultdict(list)
    differences = defaultdict(list)
    mixes = {}
    for line in paths[0].read_text(encoding="utf-8-sig").splitlines():
        words = line.split()
        if not words:
            continue
        if words[0] == "MIX":
            mixes[words[1]] = [float(t) for t in words[2:]]
        elif words[0] == "BATCH":
            timings[words[1]].append([float(t) for t in words[3:]])
        elif words[0] == "SUPERPOSE":
            differences[words[1]].append(float(words[3]))
    report = {}
    for key in ("0.004", "0.002", "0.001"):
        if len(timings[key]) != 3 or len(differences[key]) != 4 or key not in mixes:
            raise ValueError("GPU 반복과 직접 풀이 비교가 모두 필요합니다.")
        cpu_s = median(pair[0] for pair in timings[key])
        gpu_s = median(pair[1] for pair in timings[key])
        report[key] = dict(nuri_cpu_s=cpu_s, external_gpu_s=gpu_s, gain=cpu_s / gpu_s,
                           direct_error_K=max(differences[key]), mix_s=mixes[key][0], residual=mixes[key][1])
    return report


if __name__ == "__main__":
    methods = dict(gpu=gpu_summary, mesh=mesh_summary, response=response_summary)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=methods)
    parser.add_argument("output", type=Path)
    parser.add_argument("source", type=Path, nargs="+")
    args = parser.parse_args()
    report = methods[args.task](args.source)
    data = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    with args.output.open("x", encoding="utf-8", newline="\n") as target:
        target.write(data + "\n")
