# 두 겹의 띠 (strip.geo의 격자, mm)가 두께 방향의 열로 휘는 CalculiX 입력 파일을 만든다. 아래 (z < 2)는 강, 위는 알루미늄이다.
# 실행: python3 make_inp.py mesh.inp 출력.inp
#   온도는 직렬 열저항의 식으로 정한다. 맞닿은 면의 온도 차이는 알루미늄의 기준 온도를 그만큼 낮춰서 넣는다 (이은 면의 절점은 온도가 하나뿐이다).
import sys

HEIGHT_M, TOLERANCE_MM = 2e-3, 1e-6
STEEL = dict(name='STEEL', young=210e9, poisson=0.3, expansion=12e-6, conductivity=53.3)
ALUMINIUM = dict(name='ALUMINIUM', young=68.9e9, poisson=0.33, expansion=23.6e-6, conductivity=167.0)
HOT_K, AMBIENT_K, FILM, JOINT = 393.15, 293.15, 1000.0, 5000.0  # 위 면의 온도, 아래 면을 식히는 물, 열전달 계수 (W/m2K)

flux = (HOT_K - AMBIENT_K) / (1 / FILM + HEIGHT_M / STEEL['conductivity'] + 1 / JOINT + HEIGHT_M / ALUMINIUM['conductivity'])
bottom_K = AMBIENT_K + flux / FILM
joint_K = bottom_K + flux * HEIGHT_M / STEEL['conductivity']
jump_K = flux / JOINT


def temperature(z_mm):
    """강 안의 온도. 알루미늄 안에서는 실제 온도에서 맞닿은 면의 차이를 뺀 값이다."""
    z = 1e-3 * z_mm
    return bottom_K + flux * z / STEEL['conductivity'] if z <= HEIGHT_M else joint_K + flux * (z - HEIGHT_M) / ALUMINIUM['conductivity']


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

with open(sys.argv[2], 'w') as out:
    out.write('*NODE, NSET=NALL\n')
    for n, x in nodes.items():
        out.write('%d,%.12g,%.12g,%.12g\n' % (n, *(1e-3 * value for value in x)))
    for table in (STEEL, ALUMINIUM):
        out.write('*ELEMENT, TYPE=C3D10, ELSET=%s\n' % table['name'])
        for e in elements:
            is_top = sum(nodes[n][2] for n in e[1:5]) / 4 > 1e3 * HEIGHT_M
            if is_top == (table is ALUMINIUM):
                out.write(','.join(map(str, e)) + '\n')
        # CalculiX는 처음 온도에서 늘어난 양 α(T₀)(T₀ − ZERO)을 뺀다. 처음 온도의 α를 0으로 적어야 알루미늄의 기준 온도를 낮춘 것이 남는다.
        zero_K = AMBIENT_K - (jump_K if table is ALUMINIUM else 0)
        out.write('*MATERIAL, NAME=%s\n*ELASTIC\n%g, %g\n*EXPANSION, ZERO=%.9g\n0., %g\n%g, %g\n%g, 1000.\n*SOLID SECTION, ELSET=%s, MATERIAL=%s\n'
                  % (table['name'], table['young'], table['poisson'], zero_K, AMBIENT_K, table['expansion'], AMBIENT_K + 1, table['expansion'], table['name'], table['name']))
    out.write('*BOUNDARY\n')
    for n, x in nodes.items():
        if abs(x[0]) < TOLERANCE_MM:
            out.write('%d, 1, 3, 0.\n' % n)
    out.write('*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, %.9g\n*STEP\n*STATIC\n*TEMPERATURE\n' % AMBIENT_K)
    for n, x in nodes.items():
        out.write('%d, %.12g\n' % (n, temperature(x[2])))
    tip = min(nodes, key=lambda n: sum((a - b) ** 2 for a, b in zip(nodes[n], (100, 5, 4))))
    middles = [min(nodes, key=lambda n: sum((a - b) ** 2 for a, b in zip(nodes[n], (50, 5, z)))) for z in (0, 4)]
    out.write('*NSET, NSET=POINTS\n%s\n*NODE PRINT, NSET=POINTS\nU\n*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n' % ', '.join(map(str, [tip, *middles])))
print('%d nodes, %d elements, q = %.2f W/m2, T = %.3f, %.3f, %.3f, %.3f K' % (len(nodes), len(elements), flux, bottom_K, joint_K, joint_K + jump_K, HOT_K))
print('points (tip, bottom middle, top middle):', [(n, nodes[n]) for n in [tip, *middles]])
