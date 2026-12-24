# 고유 진동 입력 파일 (`../solid3d_modal/make_inp.py`가 만든 clamped.inp)에 흔들리는 힘의 응답 단계를 붙인다.
# 실행: python3 make_inp.py clamped.inp 출력.inp [당기는 응력 (Pa)]
#   x = 0.05 면에 z 방향 100 N (크기)을 고르게 준다. 감쇠비 0.02. 면 가운데에 가장 가까운 절점의 변위를 적는다.
#   당기는 응력이 0이 아니면 큰 변형 정적 해석 (NLGEOM) 뒤에 그 상태에서 흔든다.
#   당기면 (양수) 첫 공진 근처의 880 Hz에서만 흔들고, 일정한 응력과 흔들리는 응력을 함께 적는다 (read_combined_stress.py가 읽는다).
import sys

FORCE_N = 100.0
MODE_COUNT = 40
pull_pa = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
FREQUENCIES_HZ = [880.0] if pull_pa > 0 else [400.0, 683.0 if pull_pa < 0 else 789.0, 1500.0, 2720.0]
TOLERANCE = 1e-8

text = open(sys.argv[1]).read()
head = text[:text.index('*STEP')]
nodes = {}
elements = []
mode = None
for line in head.splitlines():
    if line.startswith('*'):
        mode = 'node' if line.startswith('*NODE') else ('element' if line.startswith('*ELEMENT') else None)
    elif mode == 'node':
        parts = line.split(',')
        nodes[int(parts[0])] = tuple(float(x) for x in parts[1:4])
    elif mode == 'element':
        elements.append([int(x) for x in line.split(',')])
corners = ((0, 1, 2), (0, 3, 1), (1, 3, 2), (2, 3, 0))
middles = {(0, 1): 4, (1, 2): 5, (0, 2): 6, (0, 3): 7, (1, 3): 8, (2, 3): 9}
nodal_area = {}
for e in elements:
    for ids in corners:
        if all(abs(nodes[e[1 + i]][0] - 0.05) < TOLERANCE for i in ids):
            a, b, c = (nodes[e[1 + i]] for i in ids)
            area = abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])) / 2
            for i in range(3):
                for j in range(i + 1, 3):
                    node = e[1 + middles[tuple(sorted((ids[i], ids[j])))]]
                    nodal_area[node] = nodal_area.get(node, 0.0) + area / 3
total = sum(nodal_area.values())
tip = min(nodal_area, key=lambda n: (nodes[n][1]) ** 2 + (nodes[n][2]) ** 2)
with open(sys.argv[2], 'w') as out:
    out.write(head)
    out.write('*NSET, NSET=TIP\n%d\n' % tip)
    perturbation = ''
    if pull_pa != 0:
        out.write('*STEP, NLGEOM\n*STATIC\n1., 1.\n*CLOAD\n')
        for node, area in nodal_area.items():
            out.write('%d, 1, %.12g\n' % (node, pull_pa * area))
        out.write('*NODE PRINT, NSET=TIP\nU\n%s*END STEP\n' % ('*EL FILE\nS\n' if pull_pa > 0 else ''))
        perturbation = ', PERTURBATION'
    out.write('*STEP%s\n*FREQUENCY, STORAGE=YES\n%d\n*END STEP\n' % (perturbation, MODE_COUNT))
    # 진동수 하나에 단계 하나. 점 수 2는 구간의 양 끝만 뜻한다.
    for frequency in FREQUENCIES_HZ:
        out.write('*STEP%s\n*STEADY STATE DYNAMICS\n%g, %g, 2, 1.\n' % (perturbation, frequency, frequency + 0.001))
        out.write('*MODAL DAMPING\n1, %d, 0.02\n*CLOAD\n' % MODE_COUNT)
        for node, area in nodal_area.items():
            out.write('%d, 3, %.12g\n' % (node, FORCE_N * area / total))
        out.write('*NODE PRINT, NSET=TIP\nU\n')
        if frequency in (789.0, 880.0):
            out.write('*EL FILE\nS\n')  # read_stress.py나 read_combined_stress.py가 읽는다.
        out.write('*END STEP\n')
print('tip node', tip, nodes[tip])
