"""Nuri의 같은 강성 행렬로 CPU와 GPU를 비교한다. 유한요소 조립은 Julia가 수행한다."""
import argparse
import json
from pathlib import Path
from statistics import median
from time import perf_counter
import tomllib
import numpy as np
from scipy.sparse import csr_matrix, diags
from scipy.sparse.linalg import cg


def read_system(path, with_reference=True):
    raw = tomllib.loads((path / "summary.toml").read_text(encoding="utf-8"))
    n = raw["nodes"]
    rows = np.fromfile(path / "row.bin", "<i4")
    cols = np.fromfile(path / "column.bin", "<i4")
    values = np.fromfile(path / "values.bin", "<f8")
    rhs = np.fromfile(path / "rhs.bin", "<f8")
    reference = np.fromfile(path / "temperature.bin", "<f8") if with_reference else None
    if len(rows) != n + 1 or len(rhs) != n or (with_reference and len(reference) != n) or len(values) != raw["nonzeros"]:
        raise ValueError("행렬과 벡터의 크기가 맞지 않습니다.")
    if rows[0] != 0 or rows[-1] != len(cols) or len(cols) != len(values) or np.any(np.diff(rows) < 1):
        raise ValueError("행의 시작 위치가 올바르지 않습니다.")
    arrays = (values, rhs, reference) if with_reference else (values, rhs)
    if cols.min() < 0 or cols.max() >= n or not all(np.isfinite(v).all() for v in arrays):
        raise ValueError("행렬 또는 온도 자료를 확인하세요.")
    matrix = csr_matrix((values, cols, rows), shape=(n, n))
    if np.any(matrix.diagonal() <= 0):
        raise ValueError("양의 대각 원소가 필요합니다.")
    return matrix, rhs, reference


def cpu_cg(matrix, rhs):
    steps = []
    start = perf_counter()
    inv = diags(1.0 / matrix.diagonal(), format="csr")
    x, code = cg(matrix, rhs, M=inv, rtol=1e-10, atol=0, maxiter=5000, callback=lambda _: steps.append(None))
    elapsed = perf_counter() - start
    if code != 0:
        raise RuntimeError("SciPy CG 수렴 실패")
    return x, len(steps), elapsed


def gpu_setup():
    import pyopencl as cl
    choices = [dev for platform in cl.get_platforms() for dev in platform.get_devices()
               if dev.type & cl.device_type.GPU and dev.double_fp_config and dev.max_work_group_size >= 128]
    if not choices:
        raise RuntimeError("배정밀도 OpenCL GPU가 필요합니다. CPU 시험은 --cpu-only를 쓰세요.")
    start = perf_counter()
    context = cl.Context([choices[0]])
    queue = cl.CommandQueue(context)
    src = Path(__file__).with_name("thermal_check.cl").read_text(encoding="utf-8")
    program = cl.Program(context, src).build()
    return cl, context, queue, program, perf_counter() - start


def gpu_check(setup, matrix, rhs, sample_x, measure=True, extra=None):
    cl, context, queue, program, _ = setup
    flags = cl.mem_flags
    n = np.int32(len(rhs))
    size = ((int(n) + 127) // 128 * 128,)
    groups = min(128, size[0] // 128)
    part = np.zeros(groups)
    read = lambda data: cl.Buffer(context, flags.READ_ONLY | flags.COPY_HOST_PTR, hostbuf=data)
    writable = lambda data: cl.Buffer(context, flags.READ_WRITE | flags.COPY_HOST_PTR, hostbuf=data)
    multiply = cl.Kernel(program, "multiply")
    update = cl.Kernel(program, "update")
    steer = cl.Kernel(program, "steer")
    dot_parts = cl.Kernel(program, "dot_parts")
    partial = cl.Buffer(context, flags.WRITE_ONLY, int(part.nbytes))
    def dot(left, right):
        dot_parts(queue, (groups * 128,), (128,), n, left, right, partial, cl.LocalMemory(1024))
        cl.enqueue_copy(queue, part, partial, is_blocking=True)
        return part.sum()

    # 측정마다 행렬, 입력 벡터, 결과를 모두 옮긴다. 런타임 초기화는 따로 적는다.
    data = (matrix.indptr, matrix.indices, matrix.data)
    a_rows, a_cols, a_data, vector = [read(array) for array in (*data, sample_x)]
    product = cl.Buffer(context, flags.READ_WRITE, int(rhs.nbytes))
    result = np.empty_like(rhs)
    def matvec(x):
        multiply(queue, size, (128,), n, a_rows, a_cols, a_data, x, product)

    matvec(vector)
    queue.finish()
    transfer = []
    resident = []
    for _ in range(7 if measure else 1):
        start = perf_counter()
        for target, array in zip((a_rows, a_cols, a_data, vector), (*data, sample_x)):
            cl.enqueue_copy(queue, target, array, is_blocking=False)
        matvec(vector)
        cl.enqueue_copy(queue, result, product, is_blocking=True)
        transfer.append(perf_counter() - start)
        start = perf_counter()
        count = 40 if measure else 1
        for _ in range(count):
            matvec(vector)
        queue.finish()
        resident.append((perf_counter() - start) / count)
    expected = matrix @ sample_x
    matvec_error = np.linalg.norm(expected - result) / np.linalg.norm(expected)
    if not matvec_error < 1e-12:
        raise RuntimeError("CPU와 GPU 행렬 곱이 맞지 않습니다.")

    start = perf_counter()
    # 전체 CG 시간에는 초기 계수 전송, 부분합 처리, 최종 온도 복사가 포함된다.
    if measure:
        for target, array in zip((a_rows, a_cols, a_data), data):
            cl.enqueue_copy(queue, target, array, is_blocking=False)
    inv = 1.0 / matrix.diagonal()
    inverse = read(inv)
    def solve_column(rhs):
        x = writable(np.zeros_like(rhs))
        residual = writable(rhs)
        pre = writable(inv * rhs)
        direction = writable(inv * rhs)
        threshold = np.linalg.norm(rhs) ** 2 * 1e-20
        previous = dot(residual, pre)
        for step in range(1, 5001):
            matvec(direction)
            denominator = dot(direction, product)
            if not np.isfinite(denominator) or denominator <= 0:
                raise RuntimeError("CG의 양의 정부호 조건을 확인하세요.")
            alpha = np.float64(previous / denominator)
            update(queue, size, (128,), n, alpha, x, direction, residual, product, inverse, pre)
            if dot(residual, residual) <= threshold:
                break
            current = dot(residual, pre)
            steer(queue, size, (128,), n, np.float64(current / previous), pre, direction)
            previous = current
        else:
            raise RuntimeError("GPU CG 수렴 실패")
        cl.enqueue_copy(queue, result, x, is_blocking=True)
        return result.copy(), step

    if extra is not None:
        columns = [solve_column(rhs)]
        for column in extra:
            columns.append(solve_column(column))
        return [item[0] for item in columns], [item[1] for item in columns]
    answer, step = solve_column(rhs)
    elapsed = perf_counter() - start
    stats = dict(gpu_cg_s=elapsed, gpu_steps=step, gpu_resident_s=median(resident), gpu_copied_s=median(transfer),
                 matvec_relative=float(matvec_error))
    return answer, stats


def compare(path, setup):
    matrix, rhs, reference = read_system(path)
    if not np.linalg.norm(rhs) > 0:
        raise ValueError("시험은 0이 아닌 하중이 필요합니다.")
    sample_x = np.random.default_rng(20261227).normal(size=len(rhs))
    timings = []
    for _ in range(7):
        start = perf_counter()
        for _ in range(40):
            matrix @ sample_x
        timings.append((perf_counter() - start) / 40)
    cpu_x, cpu_steps, cpu_time = cpu_cg(matrix, rhs)
    stats = dict(case=path.name, nodes=len(rhs), nnz=matrix.nnz, cpu_matvec_s=median(timings), cpu_cg_s=cpu_time,
                 cpu_steps=cpu_steps, cpu_delta_K=float(np.abs(cpu_x - reference).max()),
                 cpu_residual=float(np.linalg.norm(matrix @ cpu_x - rhs) / np.linalg.norm(rhs)))
    if setup is not None:
        gpu_x, gpu_stats = gpu_check(setup, matrix, rhs, sample_x)
        stats.update(gpu_stats)
        stats.update(gpu_residual=float(np.linalg.norm(matrix @ gpu_x - rhs) / np.linalg.norm(rhs)),
                     gpu_delta_K=float(np.abs(gpu_x - reference).max()),
                     cpu_gpu_delta_K=float(np.abs(cpu_x - gpu_x).max()))
    for name, value in stats.items():
        if name.endswith("_residual") and not value <= 1e-9:
            raise RuntimeError("다시 계산한 잔차 초과 " + name)
        if name.endswith("_delta_K") and not value <= 1e-5:
            raise RuntimeError("다시 계산한 온도 차이 초과 " + name)
    print(json.dumps(stats), flush=True)
    return stats


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cpu-only", action="store_true")
    args = parser.parse_args()
    setup = None if args.cpu_only else gpu_setup()
    run = {"cases": []}
    if setup is not None:
        dev = setup[2].device
        run.update(gpu=dev.name, driver=dev.driver_version, setup_s=setup[4])
    for path in sorted(args.folder.glob("h*/summary.toml"), reverse=True):
        run["cases"].append(compare(path.parent, setup))
    if not run["cases"]:
        raise RuntimeError("먼저 run_module.jl로 온도를 계산하세요.")
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(run, stream, ensure_ascii=False, indent=2, allow_nan=False)
