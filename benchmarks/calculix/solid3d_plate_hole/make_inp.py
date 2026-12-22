# Gmsh 격자 (C3D10)로 구멍 뚫린 판 당기기의 CalculiX 입력 파일을 만든다.
# 실행: python3 make_inp.py plate.inp pull.inp
import sys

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
          if all(abs(nodes[e[1 + i]][0] - 0.05) < TOLERANCE for i in ids)]
with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *x))
    out.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
    for e in elements:
        out.write(','.join(map(str, e)) + '\n')
    out.write('*MATERIAL, NAME=STEEL\n*ELASTIC\n200e9, 0.3\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL\n')
    out.write('*STEP\n*STATIC\n*BOUNDARY\n')
    for axis, value in ((0, -0.05), (1, -0.03), (2, -0.005)):
        for n in on_plane(axis, value):
            out.write('%d, %d, %d, 0.\n' % (n, axis + 1, axis + 1))
    out.write('*DLOAD\n')
    for element, face in pulled:
        out.write('%d, P%d, -100e6\n' % (element, face))
    out.write('*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n')
print(len(nodes), 'nodes', len(elements), 'elements', len(pulled), 'loaded faces')
