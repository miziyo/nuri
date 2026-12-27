"""외부 OpenCL 파일럿. 같은 행렬을 받아 선형계만 푼다. Nuri에 Python 의존성을 추가하지 않는다."""
from pathlib import Path
import sys
import numpy as np
from compare_gpu import read_system, gpu_setup, gpu_check


def solve(folder):
    matrix, rhs, _ = read_system(folder, with_reference=False)
    if np.linalg.norm(rhs) == 0:
        raise ValueError("영 하중은 Julia에서 처리합니다.")
    setup = gpu_setup()
    sample = np.linspace(0.125, 1.875, matrix.shape[1], dtype=np.float64)
    extras_file = folder / "extra.bin"
    extra = []
    if extras_file.exists():
        if extras_file.stat().st_size % rhs.nbytes != 0:
            raise ValueError("여러 열원의 파일 크기가 올바르지 않습니다.")
        extra = np.fromfile(extras_file, "<f8").reshape(-1,len(rhs))
        if np.any(~np.isfinite(extra)) or np.any(np.linalg.norm(extra,axis=1)==0):
            raise ValueError("유한한 열원과 0이 아닌 하중이 필요합니다.")
    solutions, steps = gpu_check(setup, matrix, rhs, sample, measure=False, extra=extra)
    for vector,solution in zip([rhs, *extra],solutions):
        relative = np.linalg.norm(matrix @ solution - vector) / np.linalg.norm(vector)
        if not np.isfinite(solution).all() or not relative <= 1e-9:
            raise RuntimeError("GPU에서 계산한 해의 잔차가 큽니다.")
    with (folder / "result.bin").open("xb") as stream:
        for solution in solutions:
            solution.astype("<f8", copy=False).tofile(stream)
    with (folder / "steps.txt").open("x", encoding="ascii") as stream:
        for count in steps:
            print(count,file=stream)


if __name__ == "__main__":
    solve(Path(sys.argv[1]))
