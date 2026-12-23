# shake.frd에서 789 Hz로 흔들 때 한 주기의 최대 von Mises 응력이 가장 큰 절점을 찾는다.
# 실행: python3 read_stress.py shake.frd
# 응력 Re(s e^{iθ})의 한 주기 최대는 √(3/4 (Σ|d_ij|² + |Σ d_ij²|))이다 (d는 편차 응력).
import math
import sys

nodes = {}
blocks = {}
target = None
for line in open(sys.argv[1]):
    if line.startswith('    2C'):
        target = nodes
    elif line.startswith(' -4'):
        target = blocks.setdefault(line.split()[1], {})
    elif line.startswith(' -3'):
        target = None
    elif line.startswith(' -1') and target is not None:
        number = int(line[3:13])
        target.setdefault(number, [float(line[start:start + 12]) for start in range(13, len(line.rstrip()) - 11, 12)])


def cycle_peak(real, imaginary):
    xx, yy, zz, xy, yz, zx = (complex(a, b) for a, b in zip(real, imaginary))
    mean = (xx + yy + zz) / 3
    parts = [xx - mean, yy - mean, zz - mean, xy, xy, yz, yz, zx, zx]
    return math.sqrt(0.75 * (sum(abs(part) ** 2 for part in parts) + abs(sum(part * part for part in parts))))


peaks = {number: cycle_peak(real, blocks['STRESSI'][number]) for number, real in blocks['STRESS'].items()}
largest = max(peaks, key=peaks.get)
print('%.2f MPa at' % (peaks[largest] / 1e6), nodes[largest])
