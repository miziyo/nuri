# 진동수마다의 복소 응답을 세기로 곱해 적분한다: 끝 가운데의 1σ 변위, 구멍 가장자리의 1σ von Mises 응력, 1초의 봉우리 수.
# 실행: python3 read_random.py 이름 [구멍의 x y 반지름 (m) ...] (이름.dat와 이름.frd)
#   구멍마다 그 표면의 절점에서 1σ 응력이 가장 큰 자리를 찾는다. 적지 않으면 이 폴더의 판의 구멍이다.
#   바닥 가속도의 세기는 1 (m/s²)²/Hz로 고르다 (20~6000 Hz).
import sys

import numpy as np

name = sys.argv[1]
given = [float(x) for x in sys.argv[2:]] or [-0.02, 0.005, 0.008]
holes = [given[k:k + 3] for k in range(0, len(given), 3)]
moves = {}
time = None
for line in open(name + '.dat'):
    if 'displacements' in line:
        time = float(line.split()[-1])
    elif time is not None and line.split() and line.split()[0].isdigit():
        moves.setdefault(time, []).append([float(x) for x in line.split()[1:4]])
is_at = lambda place, hole: abs(((place[0] - hole[0]) ** 2 + (place[1] - hole[1]) ** 2) ** 0.5 - hole[2]) < 1e-6
places, blocks, frequency, target = {}, {}, None, None  # 결과 파일이 커서 구멍 표면의 절점만 남긴다. 절점의 좌표가 먼저 나온다.
for line in open(name + '.frd'):
    if line.startswith('    2C'):
        target = places
    elif line.startswith('  100CL'):
        frequency = float(line[12:24])
    elif line.startswith(' -4'):
        target = blocks.setdefault(line.split()[1], {}).setdefault(frequency, {})
    elif line.startswith(' -3'):
        target = None
    elif line.startswith(' -1') and target is not None:
        text, number = line.rstrip(), int(line[3:13])
        if target is places:
            place = [float(text[start:start + 12]) for start in range(13, len(text) - 11, 12)]
            if any(is_at(place, hole) for hole in holes):
                places[number] = place
        elif number in places:
            target[number] = [float(text[start:start + 12]) for start in range(13, len(text) - 11, 12)]


def integrate(values, at):
    # 공진 둘레에서 세기의 역수는 진동수의 매끈한 함수다. 구간 두 개마다 역수를 포물선으로 이어 촘촘히 적분한다.
    values = values.reshape(len(at), -1)
    total = np.zeros(values.shape[1])
    for k in range(0, len(at) - 2, 2):
        a, b, c = at[k:k + 3]
        x = np.linspace(a, c, 201)[:, None]
        p, q, r = 1 / values[k:k + 3]
        inverse = p * (x - b) * (x - c) / ((a - b) * (a - c)) + q * (x - a) * (x - c) / ((b - a) * (b - c)) + r * (x - a) * (x - b) / ((c - a) * (c - b))
        total += np.trapezoid(1 / inverse, x, axis=0)
    return total


hertz = np.array(sorted(blocks['STRESS']))
# 고정한 면의 가장자리는 이론 응력이 무한대라 구멍의 표면만 본다.
print('%d frequencies' % len(hertz))
for hole in holes:
    numbers = [n for n, place in sorted(places.items()) if is_at(place, hole)]
    if not numbers:  # 구멍이 없는 형상
        continue
    stress = np.array([[complex(*pair) for pair in zip(blocks['STRESS'][f][n], blocks['STRESSI'][f][n])] for f in hertz for n in numbers]).reshape(len(hertz), len(numbers), 6)
    stress[..., :3] -= stress[..., :3].mean(axis=2, keepdims=True)
    density = 1.5 * (np.abs(stress[..., :3]) ** 2).sum(axis=2) + 3 * (np.abs(stress[..., 3:]) ** 2).sum(axis=2)
    moments = {n: integrate(density * hertz[:, None] ** n, hertz) for n in (0, 1, 2, 4)}
    best = int(np.argmax(moments[0]))
    print('rms von Mises %.5g Pa at' % np.sqrt(moments[0][best]), places[numbers[best]], 'peaks/s %.5g' % np.sqrt(moments[4][best] / moments[2][best]))
    print('moments', *['%.5g' % moments[n][best] for n in (0, 1, 2, 4)])
at = np.array(sorted(moves))
u = np.array([[complex(a, b) for a, b in zip(*moves[f][:2])] for f in at])
print('tip rms displacement', *['%.5g' % x for x in np.sqrt(integrate(np.abs(u) ** 2, at))])
