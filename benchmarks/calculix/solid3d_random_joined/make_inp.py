# 길이로 이은 판 두 장 (plates.geo의 격자, mm)의 바닥을 흔드는 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py mesh.inp 출력.inp
#   x < 60 mm는 강철, 나머지는 알루미늄이다. x = 0을 고정하고, 바닥 가속도 1 m/s² (방향 (0, 0.6, 0.8))을 부품 전체의 힘 −ρa로 준다.
#   끝 가운데의 변위와 모든 절점의 응력을 진동수마다 적는다 (../solid3d_random/read_random.py가 읽는다).
import sys

SPLIT_MM, TIP_MM, TOLERANCE_MM = 60.0, (120.0, 0.0, 4.0), 1e-5
MODE_COUNT, RANGE_HZ = 30, (20.0, 3000.0)
POINTS_PER_INTERVAL = 41  # 홀수여야 read_random.py의 적분이 맞는다. 21이면 끝의 1σ 변위가 0.2% 다르다.
DIRECTION = (0.0, 0.6, 0.8)

nodes, elements, mode = {}, [], None
for line in open(sys.argv[1]):
    if line.startswith('*'):
        head = line.upper()
        mode = 'node' if head.startswith('*NODE') else ('element' if head.startswith('*ELEMENT') and 'C3D10' in head else None)
    elif mode == 'node':
        parts = line.split(',')
        nodes[int(parts[0])] = tuple(float(x) for x in parts[1:4])
    elif mode == 'element':
        elements.append([int(x) for x in line.split(',') if x.strip()])
is_steel = lambda e: sum(nodes[n][0] for n in e[1:5]) / 4 < SPLIT_MM
tip = min(nodes, key=lambda n: sum((a - b) ** 2 for a, b in zip(nodes[n], TIP_MM)))

with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *(1e-3 * value for value in x)))
    for name, chosen in (('STEEL', [e for e in elements if is_steel(e)]), ('ALUMINIUM', [e for e in elements if not is_steel(e)])):
        out.write('*ELEMENT, TYPE=C3D10, ELSET=%s\n' % name)
        for e in chosen:
            out.write(','.join(map(str, e)) + '\n')
    out.write('*MATERIAL, NAME=STEEL\n*ELASTIC\n200e9, 0.3\n*DENSITY\n7800\n*MATERIAL, NAME=ALUMINIUM\n*ELASTIC\n70e9, 0.33\n*DENSITY\n2700\n')
    out.write('*SOLID SECTION, ELSET=STEEL, MATERIAL=STEEL\n*SOLID SECTION, ELSET=ALUMINIUM, MATERIAL=ALUMINIUM\n*BOUNDARY\n')
    for n, x in nodes.items():
        if abs(x[0]) < TOLERANCE_MM:
            out.write('%d, 1, 3, 0.\n' % n)
    out.write('*NSET, NSET=TIP\n%d\n' % tip)
    out.write('*STEP\n*FREQUENCY, STORAGE=YES\n%d\n*END STEP\n' % MODE_COUNT)
    out.write('*STEP\n*STEADY STATE DYNAMICS\n%g, %g, %d, 4.\n*MODAL DAMPING\n1, %d, 0.02\n*DLOAD\n' % (*RANGE_HZ, POINTS_PER_INTERVAL, MODE_COUNT))
    for name in ('STEEL', 'ALUMINIUM'):
        out.write('%s, GRAV, 1., %g, %g, %g\n' % (name, *(-x for x in DIRECTION)))
    out.write('*NODE PRINT, NSET=TIP\nU\n*EL FILE\nS\n*END STEP\n')
print(len(nodes), 'nodes', len(elements), 'elements', 'tip', nodes[tip])
