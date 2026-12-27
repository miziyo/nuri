"""같은 배터리 모듈 형상에서 Gmsh의 병렬 표면 메시에 걸리는 시간과 접합 품질을 확인한다."""
import argparse
import csv
import os
import sys
import subprocess
import tempfile
import faulthandler
from pathlib import Path
from time import perf_counter
import tomllib
import gmsh
import numpy as np


def make_pack(settings, cols, rows):
    occ = gmsh.model.occ
    dx, dy = settings["pitch_m"]
    width, depth, height = settings["cell_size_m"]
    thickness = settings["plate_thickness_m"]
    plate = occ.addBox(0, 0, 0, dx * cols, dy * rows, thickness)
    solids = []
    for row in range(rows):
        for col in range(cols):
            x = (col + 0.5) * dx - width / 2
            y = (row + 0.5) * dy - depth / 2
            solids.append((3, occ.addBox(x, y, thickness, width, depth, height)))
    occ.fragment([(3, plate)], solids)
    occ.synchronize()
    volumes = gmsh.model.getEntities(3)
    if len(volumes) != len(solids) + 1:
        raise RuntimeError("부품 수 불일치")
    faces = gmsh.model.getEntities(2)
    shared = [(dim, tag) for dim, tag in faces if len(gmsh.model.getAdjacencies(dim, tag)[0]) == 2]
    area = sum(occ.getMass(dim, tag) for dim, tag in shared)
    expected = len(solids) * width * depth
    if len(shared) != len(solids) or abs(area - expected) > 1e-10:
        raise RuntimeError("셀과 냉각판 사이의 접촉면 불일치")
    total = sum(occ.getMass(dim, tag) for dim, tag in faces)
    return volumes, faces, len(shared), total


def validate(volumes, faces, total):
    mesh = gmsh.model.mesh
    node_ids, xyz, _ = mesh.getNodes()
    coordinates = np.empty((int(node_ids.max()) + 1, 3))
    coordinates[node_ids] = xyz.reshape(-1, 3)
    kinds, tags, nodes = mesh.getElements(2)
    counts = {2: 0, 3: 0}
    area = 0.0
    tiles = []
    for kind, elements, corners in zip(kinds, tags, nodes):
        if kind not in counts:
            raise ValueError("검증 대상은 일차 삼각형과 사각형입니다.")
        counts[kind] += len(elements)
        points = coordinates[corners.reshape(-1, int(kind) + 1)]
        for i in range(1, int(kind)):
            cross = np.cross(points[:, i] - points[:, 0], points[:, i+1] - points[:, 0])
            area += np.linalg.norm(cross, axis=1).sum() / 2
        tiles.append(np.asarray(mesh.getElementQualities(elements, "minSICN")))
    quality = np.concatenate(tiles)
    if not np.isfinite(quality).all() or quality.min() <= 0 or abs(area - total) > 1e-8 * total:
        raise RuntimeError("요소 품질 또는 면적 검증 실패")
    # 같은 꼭짓점 번호를 쓴 모서리가 닫힌 부품에서 정확히 두 번 나타나는지 확인한다.
    edges = {}
    for dim, tag in faces:
        parts = []
        for kind, vertices in zip(*mesh.getElements(dim, tag)[::2]):
            ring = vertices.reshape(-1, int(kind) + 1)
            pairs = np.stack((ring, np.roll(ring, -1, axis=1)), axis=-1).reshape(-1, 2)
            parts.append(pairs.min(axis=1) * np.uint64(len(coordinates)) + pairs.max(axis=1))
        edges[tag] = np.concatenate(parts)
    for volume in volumes:
        boundary = gmsh.model.getBoundary([volume], oriented=False)
        keys = np.concatenate([edges[tag] for _, tag in boundary])
        _, hits = np.unique(keys, return_counts=True)
        if not np.all(hits == 2):
            raise RuntimeError("열린 모서리 또는 중복 접합이 발견되었습니다.")
    return dict(tri=counts[2], quad=counts[3], min_sicn=float(quality.min()), p05_sicn=float(np.quantile(quality, 0.05)),
                area_error=float(abs(area - total) / total), nodes=len(node_ids))


def run(args):
    settings = tomllib.loads(args.source.read_text(encoding="utf-8"))["module"]
    faulthandler.dump_traceback_later(180, exit=True)
    gmsh.initialize([], readConfigFiles=False)
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", args.threads[0])
        gmsh.option.setNumber("Mesh.MaxNumThreads2D", args.threads[0])
        gmsh.model.add("cell_plate")
        start = perf_counter()
        volumes, faces, shared, area = make_pack(settings, args.cols, args.rows)
        cad_s = perf_counter() - start
        print(gmsh.__version__, "OpenMP" in gmsh.option.getString("General.BuildOptions"),
              "면", len(faces), "접촉", shared, "형상 생성", round(cad_s, 4), flush=True)
        options = {"Mesh.Algorithm": 6, "Mesh.RecombinationAlgorithm": args.recombine, "Mesh.MeshSizeMin": args.size,
                   "Mesh.MeshSizeMax": args.size, "Mesh.ElementOrder": 1, "Mesh.MaxNumThreads1D": 1}
        for name, value in options.items():
            gmsh.option.setNumber(name, value)
        mesh = gmsh.model.mesh
        mesh.generate(1)
        # 1차원 경계를 고정하고 2차원 생성과 재결합 시간만 잰다.
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = None
            for algorithm in [args.mode]:
                gmsh.option.setNumber("Mesh.RecombineAll", int(algorithm == "quad"))
                for sample in range(args.repeat + 1):
                    order = args.threads
                    for workers in order:
                        mesh.clear(faces)
                        start = perf_counter()
                        mesh.generate(2)
                        elapsed = perf_counter() - start
                        stats = validate(volumes, faces, area)
                        if algorithm == "quad" and stats["quad"] == 0:
                            raise RuntimeError("사각형 재결합 결과가 비었습니다.")
                        row = dict(version=gmsh.__version__, recombine=args.recombine, cells=shared, size_m=args.size, faces=len(faces),
                                   mode=algorithm, workers=workers, sample=sample, seconds=elapsed, **stats)
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=row.keys())
                            writer.writeheader()
                        writer.writerow(row)
                        stream.flush()
                        print(algorithm, sample, workers, round(elapsed, 4), stats["tri"], stats["quad"],
                              round(stats["min_sicn"], 4), flush=True)
    finally:
        gmsh.finalize()
        faulthandler.cancel_dump_traceback_later()


def run_separate(args):
    """각 메싱 방법과 스레드 수를 전용 프로세스에서 비교한다."""
    modes = ["tri", "quad"] if args.mode == "both" else [args.mode]
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = None
        for mode in modes:
            for workers in args.threads:
                with tempfile.TemporaryDirectory(dir=args.output.parent) as td:
                    target = Path(td) / "worker.csv"
                    command = [sys.executable, "-B", "-X", "utf8", str(Path(__file__).resolve()),
                               str(args.source), str(target), "--cols", str(args.cols), "--rows", str(args.rows),
                               "--size", str(args.size), "--threads", str(workers), "--repeat", str(args.repeat),
                               "--mode", mode, "--recombine", str(args.recombine)]
                    environment = dict(os.environ, OMP_NUM_THREADS=str(workers), OMP_DYNAMIC="FALSE")
                    subprocess.run(command, env=environment, check=True)
                    with target.open(encoding="utf-8") as data:
                        reader = csv.DictReader(data)
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=reader.fieldnames)
                            writer.writeheader()
                        writer.writerows(reader)
                        stream.flush()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--mode", choices=("tri", "quad", "both"), default="both")
    parser.add_argument("--recombine", type=int, choices=(0, 1), default=0)
    parser.add_argument("--cols", type=int, default=2)
    parser.add_argument("--rows", type=int, default=2)
    parser.add_argument("--size", type=float, default=0.002)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--threads", type=int, nargs="+", default=[1, 2, 4, 6])
    args = parser.parse_args()
    if args.mode == "both" or len(args.threads) > 1:
        run_separate(args)
    else:
        run(args)
