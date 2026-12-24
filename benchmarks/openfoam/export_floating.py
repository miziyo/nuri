# interFoam 기록에서 떠 있는 몸의 자리 y (m)와 기울기 (도)를 읽어 고른 시각마다 CSV로 쓴다.
# 쓰임: export_floating.py <기록> <CSV> <시간 간격 s>
import math
import sys


def read_motion(path):
    """단계마다 (시각, 자리 y, 기울기). 한 단계에서 여러 번 적으면 마지막 값을 쓴다."""
    rows = []
    time = None
    for line in open(path):
        words = line.split()
        if line.startswith("Time ="):
            time = float(words[2])
        elif "Centre of rotation" in line:
            position = float(words[4])
        elif "Orientation:" in line:
            angle = math.degrees(math.asin(float(words[3])))
            if rows and rows[-1][0] == time:
                rows.pop()
            rows.append((time, position, angle))
    return rows


def main():
    rows = read_motion(sys.argv[1])
    interval = float(sys.argv[3])
    with open(sys.argv[2], "w") as output:
        output.write("time,y,angle\n")
        index = 0
        for step in range(1, int(rows[-1][0] / interval + 1e-6) + 1):
            time = step * interval
            while index + 2 < len(rows) and rows[index + 1][0] < time:
                index += 1
            before, after = rows[index], rows[index + 1]
            share = min(1.0, max(0.0, (time - before[0]) / (after[0] - before[0])))
            values = [before[n] + share * (after[n] - before[n]) for n in (1, 2)]
            output.write(f"{time:.4g},{values[0]:.6g},{values[1]:.5g}\n")


main()
