# 겹쳐 이은 판 두 장 (joint.geo의 격자, mm)의 고유 진동수를 구하는 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py mesh.inp 출력.inp [당기는 힘 (N)]
#   z = 0 끝을 고정한다. 힘을 주면 z = 160 끝을 z 방향으로 당기고, 당긴 상태에서 진동수를 구한다 (큰 변형의 정적 해석 뒤에 *STEP, PERTURBATION).
import sys

LENGTH_MM, TOLERANCE_MM, MODE_COUNT = 160.0, 1e-5, 6
pull_n = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0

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

# 6절점 삼각형의 고른 표면력은 가운데 절점 셋에 1/3씩 나뉘고 꼭짓점은 0이다.
corners = ((0, 1, 2), (0, 3, 1), (1, 3, 2), (2, 3, 0))
middles = {(0, 1): 4, (1, 2): 5, (0, 2): 6, (0, 3): 7, (1, 3): 8, (2, 3): 9}
nodal_area = {}
for e in elements:
    for ids in corners:
        if all(abs(nodes[e[1 + i]][2] - LENGTH_MM) < TOLERANCE_MM for i in ids):
            a, b, c = (nodes[e[1 + i]] for i in ids)
            area = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2
            for i in range(3):
                for j in range(i + 1, 3):
                    node = e[1 + middles[tuple(sorted((ids[i], ids[j])))]]
                    nodal_area[node] = nodal_area.get(node, 0.0) + area / 3
total = sum(nodal_area.values())

with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *(1e-3 * value for value in x)))
    out.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
    for e in elements:
        out.write(','.join(map(str, e)) + '\n')
    out.write('*MATERIAL, NAME=STEEL\n*ELASTIC\n200e9, 0.3\n*DENSITY\n7800\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL\n*BOUNDARY\n')
    for n, x in nodes.items():
        if abs(x[2]) < TOLERANCE_MM:
            out.write('%d, 1, 3, 0.\n' % n)
    if pull_n:
        out.write('*STEP, NLGEOM\n*STATIC\n*CLOAD\n')
        for node, area in nodal_area.items():
            out.write('%d, 3, %.12g\n' % (node, pull_n * area / total))
        out.write('*END STEP\n')
    out.write('*STEP%s\n*FREQUENCY\n%d\n*END STEP\n' % (', PERTURBATION' if pull_n else '', MODE_COUNT))
print(len(nodes), 'nodes', len(elements), 'elements', total, 'mm2 loaded')
