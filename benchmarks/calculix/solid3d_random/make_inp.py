# 고유 진동 입력 파일 (`../solid3d_modal/make_inp.py`가 만든 clamped.inp)에 바닥을 흔드는 응답 단계를 붙인다.
# 실행: python3 make_inp.py clamped.inp 출력.inp [끝 진동수 (Hz)  흔드는 방향 x y z  재는 점 x y z (m)  점의 수]
#   바닥 가속도 1 m/s²를 부품 전체의 힘 −ρa로 준다. 감쇠비 0.02. 적지 않으면 방향 (0, 0.6, 0.8), 20~6000 Hz, 구멍 뚫린 판의 끝 가운데다.
#   첫 고유 진동수가 범위의 아래 끝에 가깝고 다음 고유 진동수가 멀면 점이 많아야 한다 (겹쳐 이은 판: 21개는 +3.9%, 41개는 +0.5%, 101개를 기준으로 삼음).
#   끝 가운데의 변위와, 모든 절점의 응력을 진동수마다 적는다 (read_random.py가 읽는다).
#   *EL FILE에 NSET을 주면 CalculiX 2.24가 틀린 응력을 적는다 (789 Hz에서 0.53 MPa가 226 MPa로 나옴). 그래서 모든 절점을 적는다.
import sys

MODE_COUNT = 40
given = [float(x) for x in sys.argv[3:]] or [6000.0, 0.0, 0.6, 0.8, 0.05, 0.0, 0.0]
RANGE_HZ = (20.0, given[0])
POINTS_PER_INTERVAL = int((given[7:] or [21])[0])  # 고유 진동수 사이마다의 점. 고유 진동수 쪽에 몰린다 (bias). 홀수여야 read_random.py의 적분이 맞는다.
DIRECTION, TIP_M = given[1:4], given[4:7]

text = open(sys.argv[1]).read()
head = text[:text.index('*STEP')]
nodes, mode = {}, None
for line in head.splitlines():
    if line.startswith('*'):
        mode = 'node' if line.startswith('*NODE') else None
    elif mode == 'node':
        parts = line.split(',')
        nodes[int(parts[0])] = tuple(float(x) for x in parts[1:4])
tip = min(nodes, key=lambda n: sum((a - b) ** 2 for a, b in zip(nodes[n], TIP_M)))
with open(sys.argv[2], 'w') as out:
    out.write(head)
    out.write('*NSET, NSET=TIP\n%d\n' % tip)
    out.write('*STEP\n*FREQUENCY, STORAGE=YES\n%d\n*END STEP\n' % MODE_COUNT)
    out.write('*STEP\n*STEADY STATE DYNAMICS\n%g, %g, %d, 4.\n*MODAL DAMPING\n1, %d, 0.02\n' % (*RANGE_HZ, POINTS_PER_INTERVAL, MODE_COUNT))
    out.write('*DLOAD\nEALL, GRAV, 1., %g, %g, %g\n' % tuple(0.0 - x for x in DIRECTION))
    out.write('*NODE PRINT, NSET=TIP\nU\n*EL FILE\nS\n*END STEP\n')
print('tip', nodes[tip])
