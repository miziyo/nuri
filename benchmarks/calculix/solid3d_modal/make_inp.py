# Gmsh 격자 (C3D10)로 구멍 뚫린 판의 고유 진동수를 구하는 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py plate.inp 출력.inp [당기는 응력 (Pa)] [free]
#   당기는 응력이 0이 아니면 큰 변형 정적 해석 (NLGEOM) 뒤에 그 상태의 진동수를 구한다.
#   free를 주면 고정하지 않는다.
import sys

pull_pa = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
is_free = 'free' in sys.argv[4:]
nodes = {}
elements = []
mode = None
for line in open(sys.argv[1]):
    if line.startswith('*'):
        head = line.upper()
        mode = 'node' if head.startswith('*NODE') else ('element' if head.startswith('*ELEMENT') and 'C3D10' in head else None)
    elif mode == 'node':
        parts = line.split(',')
        nodes[int(parts[0])] = tuple(float(x) for x in parts[1:4])
    elif mode == 'element':
        elements.append([int(x) for x in line.split(',') if x.strip()])

TOLERANCE = 1e-8
corners = {1: (0, 1, 2), 2: (0, 3, 1), 3: (1, 3, 2), 4: (2, 3, 0)}
# 모서리 가운데 절점: 꼭짓점 두 개 → 요소 안 번호
middles = {(0, 1): 4, (1, 2): 5, (0, 2): 6, (0, 3): 7, (1, 3): 8, (2, 3): 9}
# 방향이 변하지 않는 힘. 압력 (*DLOAD)은 면을 따라 방향이 돌아서 진동수가 달라진다.
# 6절점 삼각형의 고른 표면력은 가운데 절점 셋에 1/3씩 나뉘고 꼭짓점은 0이다.
nodal_area = {}
for e in elements:
    for ids in corners.values():
        if all(abs(nodes[e[1 + i]][0] - 0.05) < TOLERANCE for i in ids):
            a, b, c = (nodes[e[1 + i]] for i in ids)
            area = abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])) / 2
            for i in range(3):
                for j in range(i + 1, 3):
                    node = e[1 + middles[tuple(sorted((ids[i], ids[j])))]]
                    nodal_area[node] = nodal_area.get(node, 0.0) + area / 3
with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *x))
    out.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
    for e in elements:
        out.write(','.join(map(str, e)) + '\n')
    out.write('*MATERIAL, NAME=STEEL\n*ELASTIC\n200e9, 0.3\n*DENSITY\n7800.\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL\n')
    if not is_free:
        out.write('*BOUNDARY\n')
        for n, x in nodes.items():
            if abs(x[0] + 0.05) < TOLERANCE:
                out.write('%d, 1, 3, 0.\n' % n)
    if pull_pa != 0:
        out.write('*STEP, NLGEOM\n*STATIC\n1., 1.\n*CLOAD\n')
        for node, area in nodal_area.items():
            out.write('%d, 1, %.12g\n' % (node, pull_pa * area))
        out.write('*END STEP\n*STEP, PERTURBATION\n')
    else:
        out.write('*STEP\n')
    out.write('*FREQUENCY\n%d\n*END STEP\n' % (12 if is_free else 6))
print(len(nodes), 'nodes', len(elements), 'elements', sum(nodal_area.values()), 'm2 loaded')
