# CalculiX 결과 (.frd, 절점 평균 응력)에서 변위와 최대 응력을 읽는다. 실행: python3 read_result.py pull.frd
import math
import sys


def von_mises(s):
    return math.sqrt(((s[0] - s[1])**2 + (s[1] - s[2])**2 + (s[2] - s[0])**2) / 2 + 3 * (s[3]**2 + s[4]**2 + s[5]**2))


fields = {}
current = None
for line in open(sys.argv[1]):
    if line.startswith('    2C'):
        current = fields.setdefault('X', {})
    elif line.startswith(' -4'):
        current = fields.setdefault(line.split()[1], {})
    elif line.startswith(' -3'):
        current = None
    elif line.startswith(' -1') and current is not None:
        current[int(line[3:13])] = [float(line[13 + 12 * i:25 + 12 * i]) for i in range((len(line.rstrip()) - 13) // 12)]
position, displacement, stress = fields['X'], fields['DISP'], fields['STRESS']
top = min(position, key=lambda n: math.dist(position[n], (0.06, 0.015, 0.005)))
print('u at', position[top], ['%.6e' % u for u in displacement[top]])


def report(name, chosen):
    n = max(chosen, key=lambda n: von_mises(stress[n]))
    print('%s: max von Mises %.5e at' % (name, von_mises(stress[n])), position[n])


def corner_distance(x):
    return min(math.hypot(x[0], x[1] - y) for y in (-0.015, 0.015))


report('whole part', stress)
report('hole wall', [n for n, x in position.items() if abs(math.hypot(x[0] + 0.03, x[1] - 0.005) - 0.008) < 2e-6])
# 뺀 거리 6 mm: 고정 면 (x = -0.06)과 오목한 모서리 (x = 0, y = ±0.015)
report('outside 6 mm', [n for n, x in position.items() if x[0] + 0.06 > 0.006 and corner_distance(x) > 0.006])
report('outside 6 mm, not hole', [n for n, x in position.items()
                                  if x[0] + 0.06 > 0.006 and corner_distance(x) > 0.006 and math.hypot(x[0] + 0.03, x[1] - 0.005) > 0.016])
report('fixed face within 6 mm', [n for n, x in position.items() if x[0] + 0.06 <= 0.006])
if 'PE' in fields:
    strain = fields['PE']
    outside = [n for n, x in position.items() if x[0] + 0.06 > 0.005 and corner_distance(x) > 0.005]
    n = max(outside, key=lambda n: strain[n][0])
    print('outside 5 mm: max plastic strain %.5e at' % strain[n][0], position[n])
