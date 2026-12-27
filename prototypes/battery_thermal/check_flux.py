"""셀 중심 유한체적법으로 합성 모듈의 열저항과 발열 분배를 독립 검산한다."""
import argparse
from pathlib import Path
from typing import NamedTuple
import tomllib
import json
import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import cg


class CellSystem(NamedTuple):
    matrix: object
    diagonal: np.ndarray
    rhs: np.ndarray
    labels: np.ndarray
    bottom: np.ndarray
    film: np.ndarray
    left: np.ndarray
    right: np.ndarray
    coeff: np.ndarray
    dimensions: tuple[int, int, int]


def control_volumes(input_data, step_m):
    """냉각수 기준 K ΔT = Q에 쓰는 열전도, 대류, 접촉과 셀별 체적 분배를 만든다."""
    cfg = input_data["module"]
    cells = input_data["cell"]
    width, depth, height = cfg["cell_size_m"]
    dx, dy = cfg["pitch_m"]
    thickness = cfg["plate_thickness_m"]
    # 경계가 계산 칸에 맞아야 같은 형상에서 비교할 수 있다.
    def count(length):
        number = int(round(length / step_m))
        if abs(number * step_m - length) > 1e-10:
            raise ValueError("셀 모서리를 지나는 간격을 지정하세요.")
        return number

    nx = count(max(cell["slot"][0] for cell in cells) * dx)
    ny = count(max(cell["slot"][1] for cell in cells) * dy)
    base = count(thickness)
    nz = base + count(height)
    region = np.full((nz, ny, nx), -1, dtype=np.int32)
    region[:base] = 0
    sources = [0.0]
    for label, cell in enumerate(cells, 1):
        col, row = cell["slot"]
        left = count((col - 0.5)*dx - width/2)
        front = count((row - 0.5)*dy - depth/2)
        portion = region[base:, front:front+count(depth), left:left+count(width)]
        if (portion >= 0).any() or portion.size != count(depth)*count(width)*count(height):
            raise ValueError("잘못된 부품 위치")
        portion[:] = label
        heat = cell["heat_W"] if "heat_W" in cell else cfg["current_A"]**2 * cell["resistance_Ohm"]
        sources.append(heat / portion.size)
    labels = region[region >= 0]
    numbers = np.full_like(region, -1)
    numbers[region >= 0] = np.arange(len(labels))
    rhs = np.asarray(sources)[labels]
    k = np.where(labels > 0, cfg["cell_conductivity_W_mK"], cfg["plate_conductivity_W_mK"])
    rows, cols, conductance = [], [], []
    for axis in (0, 1, 2):
        indices = np.swapaxes(numbers, 0, axis)
        left, right = indices[:-1].ravel(), indices[1:].ravel()
        active = (left >= 0) & (right >= 0)
        left, right = left[active], right[active]
        resistance = step_m / (2*k[left]) + step_m / (2*k[right])
        resistance += (labels[left] != labels[right]) / cfg["contact_W_m2K"]
        rows.append(left)
        cols.append(right)
        conductance.append(step_m**2 / resistance)
    left = np.concatenate(rows)
    right = np.concatenate(cols)
    coeff = np.concatenate(conductance)
    diagonal = np.bincount(left, weights=coeff, minlength=len(rhs)) + np.bincount(right, weights=coeff, minlength=len(rhs))
    bottom = numbers[0].ravel()
    film = step_m**2 / (1/cfg["film_W_m2K"] + step_m / (2 * k[bottom]))
    diagonal[bottom] += film
    lower = coo_matrix((-coeff, (left, right)), shape=(len(rhs), len(rhs))).tocsr()
    matrix = lower + lower.T + diags(diagonal)
    return CellSystem(matrix, diagonal, rhs, labels, bottom, film, left, right, coeff,
                      (count(height), count(depth), count(width)))


def assemble(input_data, step_m):
    """정상 유한체적 해의 온도와 각 접촉면의 통과 열량을 반환한다."""
    cfg = input_data["module"]
    cells = input_data["cell"]
    matrix, diagonal, rhs, labels, bottom, film, left, right, coeff, dimensions = control_volumes(input_data, step_m)
    # 냉각수 기준의 온도 상승을 푼다. 접촉 열저항은 경계에서만 한 번 더한다.
    rise, status = cg(matrix, rhs, M=diags(1 / diagonal, format="csr"), atol=0, rtol=1e-10, maxiter=3000)
    if status or not np.isfinite(rise).all():
        raise RuntimeError("유한체적법 수렴 실패")
    residual = np.linalg.norm(matrix @ rise - rhs) / np.linalg.norm(rhs)
    rejected = float(film @ rise[bottom])
    temperatures = rise + cfg["coolant_K"]
    centers = []
    tops = []
    powers = []
    for number in range(1, len(cells)+1):
        cells_K = temperatures[labels == number].reshape(dimensions)
        centers.append(float(cells_K[tuple(slice((n-1)//2, n//2+1) for n in cells_K.shape)].mean()))
        # 윗면은 단열이다. 중심 거리 h/2, 3h/2의 두 온도에서 짝함수 이차식으로 경계 온도를 복원한다.
        tops.append(float(((9*cells_K[-1] - cells_K[-2])/8).max()))
        surface = (labels[right] == number) & (labels[left] == 0)
        powers.append(float(coeff[surface] @ (rise[right[surface]]-rise[left[surface]])))
    return dict(nodes=len(labels), spacing_m=step_m, centers_K=centers, tops_K=tops, source_W=float(sum(rhs)),
                cooling_W=rejected, through_W=powers, residual=float(residual))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    data = tomllib.loads(args.source.read_text(encoding="utf-8"))
    summary = []
    for path in sorted(args.run.glob("h*/summary.toml"), reverse=True):
        case = tomllib.loads(path.read_text(encoding="utf-8"))
        check = assemble(data, case["spacing_m"])
        check["center_delta_K"] = float(np.max(np.abs(np.array(check["centers_K"]) - case["centers_K"])))
        check["top_delta_K"] = abs(max(check["tops_K"]) - max(item["max_K"] for item in case["cell"]))
        if abs(check["cooling_W"]-case["input_W"]) > 1e-7 or check["residual"] > 1e-8:
            raise RuntimeError("열수지 또는 선형계 검사가 실패했습니다.")
        print(check["spacing_m"],check["nodes"],check["cooling_W"],check["center_delta_K"],
              check["top_delta_K"],check["residual"],flush=True)
        summary.append(check)
    if not summary:
        raise RuntimeError("비교할 케이스 파일이 없습니다.")
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(summary, stream, indent=2, allow_nan=False)
