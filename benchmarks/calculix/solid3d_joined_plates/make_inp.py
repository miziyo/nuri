# 강철판 끝에 알루미늄 토막을 이은 형상 (plate.geo)을 당긴 채 흔드는 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py joined_mesh.inp 출력.inp [흔드는 진동수 (Hz)] [--load-stress]
#   x = -0.05 면을 고정하고, x = 0.08 면을 x 방향 18 kN으로 일정하게 당기면서 z 방향 50 N (크기)으로 흔든다. 감쇠비 0.02.
#   당긴 응력이 강성을 바꾸는 효과는 `--load-stress`를 줄 때만 넣는다. 진동수를 주지 않으면 고유 진동수만 구한다.
import sys

PULL_N, SHAKE_N = 18e3, 50.0
MODE_COUNT = 40
END_X_M, CLAMP_X_M, JOINT_X_M = 0.08, -0.05, 0.05
TOLERANCE = 1e-8
uses_load_stress = '--load-stress' in sys.argv
arguments = [argument for argument in sys.argv if argument != '--load-stress']
frequency = float(arguments[3]) if len(arguments) > 3 else None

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
        if all(abs(nodes[e[1 + i]][0] - END_X_M) < TOLERANCE for i in ids):
            a, b, c = (nodes[e[1 + i]] for i in ids)
            area = abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])) / 2
            for i in range(3):
                for j in range(i + 1, 3):
                    node = e[1 + middles[tuple(sorted((ids[i], ids[j])))]]
                    nodal_area[node] = nodal_area.get(node, 0.0) + area / 3
total = sum(nodal_area.values())


def write_force(out, axis, force):
    out.write('*CLOAD\n')
    for node, area in nodal_area.items():
        out.write('%d, %d, %.12g\n' % (node, axis, force * area / total))


with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *x))
    is_plate = lambda e: sum(nodes[n][0] for n in e[1:5]) / 4 < JOINT_X_M
    for name, chosen in (('PLATE', True), ('BLOCK', False)):
        out.write('*ELEMENT, TYPE=C3D10, ELSET=%s\n' % name)
        for e in elements:
            if is_plate(e) == chosen:
                out.write(','.join(map(str, e)) + '\n')
    for name, modulus, ratio, density in (('PLATE', 200e9, 0.3, 7800.0), ('BLOCK', 70e9, 0.33, 2700.0)):
        out.write('*MATERIAL, NAME=%s\n*ELASTIC\n%g, %g\n*DENSITY\n%g\n*SOLID SECTION, ELSET=%s, MATERIAL=%s\n' % (name, modulus, ratio, density, name, name))
    out.write('*BOUNDARY\n')
    for n, x in nodes.items():
        if abs(x[0] - CLAMP_X_M) < TOLERANCE:
            out.write('%d, 1, 3, 0.\n' % n)
    perturbation = ', PERTURBATION' if uses_load_stress else ''
    if frequency is not None or uses_load_stress:
        out.write('*STEP\n*STATIC\n')
        write_force(out, 1, PULL_N)
        out.write('*EL FILE\nS\n*END STEP\n')
    out.write('*STEP%s\n*FREQUENCY, STORAGE=YES\n%d\n*END STEP\n' % (perturbation, 6 if frequency is None else MODE_COUNT))
    if frequency is not None:
        out.write('*STEP%s\n*STEADY STATE DYNAMICS\n%g, %g, 2, 1.\n*MODAL DAMPING\n1, %d, 0.02\n' % (perturbation, frequency, frequency + 0.001, MODE_COUNT))
        write_force(out, 3, SHAKE_N)
        out.write('*EL FILE\nS\n*END STEP\n')
print(len(nodes), 'nodes', len(elements), 'elements', total, 'm2 loaded')
