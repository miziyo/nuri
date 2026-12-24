import sys, math
src = sys.argv[1]; out = sys.argv[2]
# 셋째 값이 있으면 비정상: 시간 간격 (s). 30 s까지 풀고 10 s마다 온도를 쓴다.
step_s = float(sys.argv[3]) if len(sys.argv) > 3 else None
# 넷째 값이 changing이면 구멍 벽의 온도와 주위 온도가 시간에 따라 변한다 (시각, 온도). 아니면 처음부터 끝까지 같다.
is_changing = len(sys.argv) > 4 and sys.argv[4] == 'changing'
hole_K = [(0, 300), (5, 400), (15, 400), (20, 320), (30, 320)] if is_changing else [(0, 400), (1000, 400)]
ambient_K = [(0, 300), (30, 330)] if is_changing else [(0, 300), (1000, 300)]
lines = open(src).read().splitlines()
nodes = {}; elems = []
mode = None
for ln in lines:
    if ln.startswith('*'):
        l = ln.upper()
        mode = 'node' if l.startswith('*NODE') else ('elem' if l.startswith('*ELEMENT') and 'C3D10' in l else None)
        continue
    if mode == 'node':
        p = [x for x in ln.split(',')]
        nodes[int(p[0])] = tuple(float(x) for x in p[1:4])
    elif mode == 'elem':
        p = [int(x) for x in ln.split(',') if x.strip()]
        elems.append(p)
R = 0.008; cx, cy = -0.02, 0.005; zt = 0.005
tol = 1e-7
hole = [n for n, (x, y, z) in nodes.items() if abs(math.hypot(x - cx, y - cy) - R) < 2e-6]
faces = {1: (0, 1, 2), 2: (0, 3, 1), 3: (1, 3, 2), 4: (2, 3, 0)}
film = []
for e in elems:
    eid, conn = e[0], e[1:]
    for f, idx in faces.items():
        zs = [nodes[conn[i]][2] for i in idx]
        if all(abs(z - zt) < tol for z in zs) or all(abs(z + zt) < tol for z in zs):
            film.append((eid, f))
probes = [(0.03, 0.0, 0.0), (0.0, 0.02, 0.0), (0.04, -0.02, 0.004), (-0.02, -0.02, -0.004)]
probe_nodes = [min(nodes, key=lambda n: sum((a - b) ** 2 for a, b in zip(nodes[n], p))) for p in probes]
with open(out, 'w') as f:
    f.write('*NODE, NSET=NALL\n')
    for n, (x, y, z) in nodes.items():
        f.write(f'{n},{x:.12g},{y:.12g},{z:.12g}\n')
    f.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
    for e in elems:
        f.write(','.join(str(v) for v in e) + '\n')
    f.write('*NSET, NSET=PROBES\n' + '\n'.join(str(n) for n in probe_nodes) + '\n')
    f.write('*MATERIAL, NAME=AL\n*CONDUCTIVITY\n200.\n*DENSITY\n2700.\n*SPECIFIC HEAT\n900.\n')
    f.write('*SOLID SECTION, ELSET=EALL, MATERIAL=AL\n')
    f.write('*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, 300.\n')
    if step_s is None:
        f.write('*STEP\n*HEAT TRANSFER, STEADY STATE\n1., 1.\n*BOUNDARY\n')
    else:
        for name, table, unit in (('HOLE', hole_K, 400), ('AMBIENT', ambient_K, 300)):
            f.write(f'*AMPLITUDE, NAME={name}\n' + ''.join(f'{time}., {value / unit:.15g}\n' for time, value in table))
        f.write(f'*STEP, INC=100000\n*HEAT TRANSFER, DIRECT\n{step_s}, 30.\n*BOUNDARY, AMPLITUDE=HOLE\n')
    for n in hole:
        f.write(f'{n}, 11, 11, 400.\n')
    f.write('*FILM\n' if step_s is None else '*FILM, AMPLITUDE=AMBIENT\n')
    for eid, fc in film:
        f.write(f'{eid}, F{fc}, 300., 200.\n')
    every = 1 if step_s is None else round(10 / step_s)
    f.write(f'*NODE PRINT, NSET=PROBES, FREQUENCY={every}\nNT\n*NODE FILE, FREQUENCY={every}\nNT\n*END STEP\n')
print(len(nodes), 'nodes', len(elems), 'elems', len(hole), 'hole nodes', len(film), 'film faces')
for p, n in zip(probes, probe_nodes):
    print(p, n, nodes[n])
