"""예제 여러 개를 Julia 프로세스 몇 개로 나눠 푼다. 한 예제가 오래 걸리거나 멈춰도 나머지는 계속 푼다.

사용: SIMSCAPE_LIBRARY=<.ssc 폴더> python3 -I run_parallel.py <예제 모음 폴더> <결과 파일> [모델 ...]
환경 변수 WORKERS (기본 3)는 동시에 돌 프로세스의 수, LIMIT_S (기본 300)는 예제 하나의 한계 시간 [s]이다.
결과는 푸는 대로 `<결과 파일>.live`에 쓴다. 줄 머리: == 풀림, !! 오류, TT 시간 초과, XX 프로세스가 죽음.
"""
import os
import queue
import re
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPOSITORY = os.path.dirname(os.path.dirname(HERE))
BATCH = 4  # 프로세스 하나가 이어서 푸는 예제의 수. Julia를 켜는 시간을 줄인다.


def read_lines(process, lines):
    for line in process.stdout:
        lines.put(line)
    lines.put(None)


def solve_batch(root, batch, results, live, limit_s):
    """batch의 예제를 차례로 푼다. 멈추면 그 예제를 적고 나머지로 다시 시작한다."""
    while batch:
        command = ["julia", "--project=.", os.path.join(HERE, "run_examples.jl"), root, *batch]
        process = subprocess.Popen(command, cwd=REPOSITORY, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        lines = queue.Queue()
        threading.Thread(target=read_lines, args=(process, lines), daemon=True).start()
        current, last, late = None, time.time(), False
        while True:
            try:
                line = lines.get(timeout=1)
            except queue.Empty:
                if time.time() - last > limit_s:
                    process.kill()
                    late = True
                    break
                continue
            if line is None:
                break
            live.write(line)
            live.flush()
            started = re.match(r"(==|!!) (\S+)", line)
            if started:
                current, last = started[2], time.time()
                results[current] = line
                if current in batch:
                    batch.remove(current)
            elif current:
                results[current] += line
        process.wait()
        if batch:
            stopped = batch.pop(0)
            results[stopped] = f"TT {stopped}  시간 초과\n" if late else f"XX {stopped}  프로세스가 죽음\n"


def main():
    root, output, *chosen = sys.argv[1:]
    models = chosen or sorted(m for m in os.listdir(root) if os.path.exists(f"{root}/{m}/{m}.ref.csv"))
    limit_s = float(os.environ.get("LIMIT_S", "300"))
    lock, results = threading.Lock(), {}

    def work():
        while True:
            with lock:
                batch = [models.pop(0) for _ in range(min(len(models), BATCH))]
            if not batch:
                return
            solve_batch(root, batch, results, live, limit_s)

    with open(output + ".live", "w") as live:
        workers = [threading.Thread(target=work) for _ in range(int(os.environ.get("WORKERS", "3")))]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join()
    with open(output, "w") as file:
        file.writelines(results[model] for model in sorted(results))


main()
