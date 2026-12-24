# 당긴 채 흔들 때 (make_inp.py에 당기는 응력을 준 결과) 절점마다 일정한 응력과 흔들리는 응력을 합친다.
# 실행: python3 read_combined_stress.py pull.frd [고정한 면에서 뺄 거리 (m)]
# 가장 큰 자리를 세 가지로 찾는다: 흔들리는 응력, 합친 응력 (한 주기를 720개로 나눔), 피로에 해로운 응력 (평균 응력 민감도 0.2, FKM 지침).
import math
import sys

SENSITIVITY = 0.2
CLAMP_X_M = -0.05
skipped_m = float(sys.argv[2]) if len(sys.argv) > 2 else 0.01
nodes = {}
blocks = []
target = None
for line in open(sys.argv[1]):
    if line.startswith('    2C'):
        target = nodes
    elif line.startswith(' -4'):
        target = {}
        blocks.append((line.split()[1], target))
    elif line.startswith(' -3'):
        target = None
    elif line.startswith(' -1') and target is not None:
        target[int(line[3:13])] = [float(line[start:start + 12]) for start in range(13, len(line.rstrip()) - 11, 12)]
steady = next(values for name, values in blocks if name == 'STRESS')
last = max(index for index, (name, _) in enumerate(blocks) if name == 'STRESSI')
imaginary = blocks[last][1]
real = next(values for name, values in reversed(blocks[:last]) if name == 'STRESS')


def deviator(xx, yy, zz, xy, yz, zx):
    mean = (xx + yy + zz) / 3
    return [xx - mean, yy - mean, zz - mean, xy, yz, zx]


def von_mises(d):
    return math.sqrt(1.5 * (d[0] ** 2 + d[1] ** 2 + d[2] ** 2) + 3 * (d[3] ** 2 + d[4] ** 2 + d[5] ** 2))


def largest_principal(xx, yy, zz, xy, yz, zx):
    mean, d = (xx + yy + zz) / 3, deviator(xx, yy, zz, xy, yz, zx)
    radius = von_mises(d) / 3
    third = d[0] * (d[1] * d[2] - yz ** 2) - xy * (xy * d[2] - yz * zx) + zx * (xy * yz - d[1] * zx)
    return mean + 2 * radius * math.cos(math.acos(max(-1.0, min(1.0, third / (2 * radius ** 3)))) / 3)


def cycle(first, wave_real, wave_imaginary, count=720):
    turns = [(math.cos(2 * math.pi * k / count), math.sin(2 * math.pi * k / count)) for k in range(count)]
    return max(von_mises([s + a * c - b * t for s, a, b in zip(first, wave_real, wave_imaginary)]) for c, t in turns)


def harm(amplitude, mean):
    if mean <= amplitude:
        return amplitude + SENSITIVITY * mean
    if mean < 3 * amplitude:
        return (1 + SENSITIVITY) * (3 * amplitude + SENSITIVITY * mean) / (3 + SENSITIVITY)
    return 3 * (1 + SENSITIVITY) ** 2 / (3 + SENSITIVITY) * amplitude


found = []
for number, first in steady.items():
    if nodes[number][0] < CLAMP_X_M + skipped_m or number not in real:
        continue
    parts = [deviator(*values) for values in (first, real[number], imaginary[number])]
    d = [complex(a, b) for a, b in zip(parts[1], parts[2])]
    full = d + d[3:]
    amplitude = math.sqrt(0.75 * (sum(abs(part) ** 2 for part in full) + abs(sum(part * part for part in full))))
    mean = min(von_mises(parts[0]), math.sqrt(3) * max(largest_principal(*first), 0.0))
    bound = von_mises(parts[0]) + amplitude
    found.append((amplitude, mean, bound, parts, nodes[number]))
largest_bound = max(entry[2] for entry in found)
totals = [(cycle(*entry[3]) if entry[2] > 0.8 * largest_bound else 0.0, entry) for entry in found]
print('흔들리는 응력 %.2f MPa (일정한 응력 %.2f) at %s' % ((lambda e: (e[0] / 1e6, e[1] / 1e6, e[4]))(max(found, key=lambda e: e[0]))))
print('합친 응력 %.2f MPa at %s' % ((lambda pair: (pair[0] / 1e6, pair[1][4]))(max(totals, key=lambda pair: pair[0]))))
print('피로에 해로운 응력 %.2f MPa (흔들림 %.2f, 일정 %.2f) at %s' % ((lambda e: (harm(e[0], e[1]) / 1e6, e[0] / 1e6, e[1] / 1e6, e[4]))(max(found, key=lambda e: harm(e[0], e[1])))))
