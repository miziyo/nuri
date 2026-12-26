"""catalog.csv의 예제를 MATLAB으로 풀어 넷리스트와 정답 값을 만든다. MATLAB R2026a와 그 제품이 있는 PC에서 돌린다.

사용: python -I extract_examples.py <자료 폴더> <제품> [모델 ...]
  <자료 폴더>/catalog.csv는 make_catalog.py로 먼저 만든다. 제품은 그 표의 product 칸이다 (예: "simscape battery").
환경 변수: MATLAB (matlab 실행 파일, 기본 matlab), WORKERS (동시에 도는 MATLAB의 수, 기본 2), BUDGET_S (모델 하나의 한계, 기본 600).
결과: <자료 폴더>/<제품의 마지막 낱말>/<모델>/ 아래의 .netlist.txt, .ref.csv, .ship.csv와 그 위의 summary.csv.
결과는 MathWorks의 자료이므로 저장소에 커밋하지 않는다. 이미 정답이 있는 모델은 건너뛴다.
"""
import csv
import glob
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
MATLAB = os.environ.get("MATLAB", "matlab")
BUDGET_S = int(os.environ.get("BUDGET_S", "600"))
START_ALLOWANCE_S = 240  # MATLAB을 켜고 예제를 받는 데 쓰는 시간


def example_jobs(root, product, out, wanted):
    """예제마다 아직 풀지 않은 모델의 목록을 만든다."""
    with open(os.path.join(root, "catalog.csv"), encoding="utf-8-sig") as file:
        rows = [row for row in csv.DictReader(file) if row["product"] == product and row["models"]]
    owner = {}
    for row in rows:
        for path in row["models"].split(";"):
            name = re.sub(r"\.(slx|mdl)$", "", os.path.basename(path), flags=re.I)
            # 여러 예제가 같은 모델을 쓰면 이름이 같은 예제의 것으로 본다.
            if name not in owner or row["example_id"].endswith("/" + name + "Example"):
                owner[name] = row["example_id"]
    jobs = {}
    for name, example in owner.items():
        if wanted and name not in wanted:
            continue
        if wanted or not os.path.exists(os.path.join(out, name, name + ".ref.csv")):
            jobs.setdefault(example, []).append(name)
    return jobs


def finished_models(log):
    with open(log, encoding="utf-8", errors="replace") as file:
        return re.findall(r"^DONE (\S+)", file.read(), re.M)


def run_matlab(example, models, work, out):
    """MATLAB 하나를 띄워 models를 풀고, 끝낸 모델의 이름을 돌려준다."""
    log = os.path.join(work, example.replace("/", "_") + ".log")
    cell = "{" + ",".join(f"'{name}'" for name in models) + "}"
    code = f"addpath('{HERE}'); run_example('{example}', {cell}, '{work}', '{out}', {BUDGET_S})"
    with open(log, "w", encoding="utf-8") as file:
        process = subprocess.Popen([MATLAB, "-batch", code], stdout=file, stderr=subprocess.STDOUT, cwd=work)
        count, last = 0, time.time()
        while process.poll() is None:
            time.sleep(2)
            if len(finished_models(log)) > count:
                count, last = len(finished_models(log)), time.time()
            if time.time() - last > BUDGET_S + START_ALLOWANCE_S:
                if os.name == "nt":  # MATLAB의 자식 프로세스까지 끝낸다.
                    subprocess.run(["taskkill", "/T", "/F", "/PID", str(process.pid)], capture_output=True)
                else:
                    process.kill()
                break
        process.wait()
    return finished_models(log)


def work_through(jobs, work, out):
    while True:
        try:
            example, models = jobs.get_nowait()
        except queue.Empty:
            return
        while models:
            done = run_matlab(example, models, work, out)
            rest = [name for name in models if name not in done]
            print(time.strftime("%H:%M:%S"), example, "끝:", " ".join(done), flush=True)
            if rest:
                print("   멈춰서 건너뜀:", rest.pop(0), flush=True)
            models = rest


def write_summary(out):
    rows = []
    for path in sorted(glob.glob(os.path.join(out, "*", "*.summary.json"))):
        with open(path, encoding="utf-8") as file:
            row = json.load(file)
        rows.append({key: " ".join(value.split()) if isinstance(value, str) else value for key, value in row.items()})
    keys = list(dict.fromkeys(["model"] + [key for row in rows for key in row]))
    with open(os.path.join(out, "summary.csv"), "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, keys)
        writer.writeheader()
        writer.writerows(rows)


def main():
    root, product, wanted = os.path.abspath(sys.argv[1]), sys.argv[2], set(sys.argv[3:])
    out, work = os.path.join(root, product.split()[-1]), os.path.join(root, "work")
    os.makedirs(out, exist_ok=True)
    os.makedirs(work, exist_ok=True)
    jobs = queue.Queue()
    for job in example_jobs(root, product, out, wanted).items():
        jobs.put(job)
    print("예제", jobs.qsize(), flush=True)
    threads = [threading.Thread(target=work_through, args=(jobs, work, out))
               for _ in range(int(os.environ.get("WORKERS", "2")))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    write_summary(out)


main()
