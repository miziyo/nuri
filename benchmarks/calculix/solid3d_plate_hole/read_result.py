# CalculiX 결과 (.frd, 절점 평균 응력)에서 변위와 구멍 벽 응력을 읽는다. 실행: python3 read_result.py pull.frd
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
wall = [n for n, x in position.items() if abs(math.hypot(x[0] + 0.02, x[1] - 0.005) - 0.008) < 2e-6]


def nearest(point, among):
    return min(among, key=lambda n: math.dist(position[n], point))


for point in ((0.05, 0.0, 0.0), (0.05, 0.03, 0.005), (0.0, 0.03, 0.005)):
    n = nearest(point, position)
    print('u', point, 'node at', position[n], ['%.6e' % u for u in displacement[n]])
for degrees in range(0, 360, 30):
    for z in (0.0, 0.005):
        point = (-0.02 + 0.008 * math.cos(math.radians(degrees)), 0.005 + 0.008 * math.sin(math.radians(degrees)), z)
        n = nearest(point, wall)
        s = stress[n]
        print('wall %3d deg z=%.4f off=%.1e sxx=%.5e vm=%.5e' % (degrees, z, math.dist(position[n], point), s[0], von_mises(s)))
top = max(stress, key=lambda n: von_mises(stress[n]))
print('max von Mises %.5e at' % von_mises(stress[top]), position[top])
