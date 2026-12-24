# 고유 진동 입력 파일 (`../solid3d_modal/make_inp.py`가 만든 clamped.inp)에 바닥을 흔드는 응답 단계를 붙인다.
# 실행: python3 make_inp.py clamped.inp 출력.inp
#   바닥 가속도 1 m/s² (방향 (0, 0.6, 0.8))을 부품 전체의 힘 −ρa로 준다. 감쇠비 0.02, 20~6000 Hz.
#   끝 가운데의 변위와, 모든 절점의 응력을 진동수마다 적는다 (read_random.py가 읽는다).
#   *EL FILE에 NSET을 주면 CalculiX 2.24가 틀린 응력을 적는다 (789 Hz에서 0.53 MPa가 226 MPa로 나옴). 그래서 모든 절점을 적는다.
import sys

MODE_COUNT = 40
RANGE_HZ = (20.0, 6000.0)
POINTS_PER_INTERVAL = 21  # 고유 진동수 사이마다의 점. 고유 진동수 쪽에 몰린다 (bias). 홀수여야 read_random.py의 적분이 맞는다.
DIRECTION = (0.0, 0.6, 0.8)

text = open(sys.argv[1]).read()
head = text[:text.index('*STEP')]
nodes, mode = {}, None
for line in head.splitlines():
    if line.startswith('*'):
        mode = 'node' if line.startswith('*NODE') else None
    elif mode == 'node':
        parts = line.split(',')
        nodes[int(parts[0])] = tuple(float(x) for x in parts[1:4])
tip = min(nodes, key=lambda n: (nodes[n][0] - 0.05) ** 2 + nodes[n][1] ** 2 + nodes[n][2] ** 2)
with open(sys.argv[2], 'w') as out:
    out.write(head)
    out.write('*NSET, NSET=TIP\n%d\n' % tip)
    out.write('*STEP\n*FREQUENCY, STORAGE=YES\n%d\n*END STEP\n' % MODE_COUNT)
    out.write('*STEP\n*STEADY STATE DYNAMICS\n%g, %g, %d, 4.\n*MODAL DAMPING\n1, %d, 0.02\n' % (*RANGE_HZ, POINTS_PER_INTERVAL, MODE_COUNT))
    out.write('*DLOAD\nEALL, GRAV, 1., %g, %g, %g\n' % tuple(-x for x in DIRECTION))
    out.write('*NODE PRINT, NSET=TIP\nU\n*EL FILE\nS\n*END STEP\n')
print('tip', nodes[tip])
