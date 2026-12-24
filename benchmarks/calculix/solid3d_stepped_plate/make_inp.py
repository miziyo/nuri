# Gmsh 격자 (C3D10)로 계단 판 당기기의 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py plate.inp pull.inp [plastic]. plastic이면 항복하는 강판을 225 MPa로 당긴다.
import sys

is_plastic = sys.argv[3:] == ['plastic']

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


def on_plane(axis, value):
    return [n for n, x in nodes.items() if abs(x[axis] - value) < TOLERANCE]


pulled = [(e[0], face) for e in elements for face, ids in corners.items()
          if all(abs(nodes[e[1 + i]][0] - 0.06) < TOLERANCE for i in ids)]
middle_nodes = {1: (4, 5, 6), 2: (7, 8, 4), 3: (8, 9, 5), 4: (9, 7, 6)}
connected = {e[0]: e[1:] for e in elements}
loaded_edges = [([connected[element][i] for i in corners[face]], [connected[element][i] for i in middle_nodes[face]]) for element, face in pulled]


def triangle_area(ids):
    a, b, c = (nodes[n] for n in ids)
    # 끝 면은 x에 수직이다.
    return abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1])) / 2


with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *x))
    out.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
    for e in elements:
        out.write(','.join(map(str, e)) + '\n')
    out.write('*MATERIAL, NAME=STEEL\n*ELASTIC\n%s, 0.3\n' % ('210e9' if is_plastic else '200e9'))
    if is_plastic:
        out.write('*PLASTIC\n235e6, 0.\n340e6, 0.05\n')
    out.write('*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL\n')
    out.write('*STEP, NLGEOM\n*STATIC\n0.1, 1.\n*BOUNDARY\n' if is_plastic else '*STEP\n*STATIC\n*BOUNDARY\n')
    for n in on_plane(0, -0.06):
        out.write('%d, 1, 3, 0.\n' % n)
    if is_plastic:
        # Nuri의 압력은 면이 기울어도 방향이 그대로다. *DLOAD는 면과 함께 도므로 절점의 힘으로 준다 (2차 삼각형: 변의 가운데 절점마다 1/3).
        forces = {}
        for ends, middles in loaded_edges:
            for n in middles:
                forces[n] = forces.get(n, 0) + 225e6 * triangle_area(ends) / 3
        out.write('*CLOAD\n')
        for n, force in forces.items():
            out.write('%d, 1, %.10g\n' % (n, force))
    else:
        out.write('*DLOAD\n')
        for element, face in pulled:
            out.write('%d, P%d, -100e6\n' % (element, face))
    out.write('*NODE FILE\nU\n*EL FILE\n%s\n*END STEP\n' % ('S, PEEQ' if is_plastic else 'S'))
print(len(nodes), 'nodes', len(elements), 'elements', len(pulled), 'loaded faces')
