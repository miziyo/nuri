# 054 시운전: HeatConductionThroughIronRodSegmented (9구간)의 Nuri 케이스를 만든다.
# 마디 이름은 Simscape 넷리스트의 번호를 쓴다: n2 밑면, n3 열 흐름 센서 뒤, n4…n20 짝수 = 질량 1…9, n21 끝면, n1 공기.
import math

segments = 9
length_m = 0.2
diameter_m = 0.025
area_m2 = math.pi * diameter_m**2 / 4
cylinder_area_m2 = math.pi * diameter_m * length_m
mass_kg = 7800 * area_m2 * length_m
lines = []
add = lines.append
add('# 054 시운전: Simscape 예제 HeatConductionThroughIronRodSegmented (9구간)를 옮긴 케이스.')
add('# make_iron_rod_segmented.py가 만든다. 손으로 고치지 않는다.')
add('# 출력: 질량 1, 3, 5, 7, 9의 온도 [K], 밑면에서 들어가는 열 흐름 [W] 순서.')
add('[case]\nname = "iron_rod_segmented"\nsolver = "system"\n')
add('[simulation]\nt_end = 2500.0\nn_steps = 250\nmethod = "bdf"\nrelative_tolerance = 1e-3\nabsolute_tolerance = 1e-3\nmaximum_step = 100.0\n')
add('[[block]]\nname = "rod"\ntype = "physical_network"\n')

def component(name, kind, nodes, **values):
    add('[[block.component]]')
    add(f'name = "{name}"')
    add(f'type = "{kind}"')
    add('nodes = [' + ', '.join(f'"{n}"' for n in nodes) + ']')
    for key, value in values.items():
        add(f'{key} = {value!r}')
    add('')

for k in (1, 3, 5, 7, 9):
    component(f'Sensor{k}', 'temperature_sensor', [f'n{2 * k + 2}', 'ground'])
component('BaseHeatFlow', 'heat_flow_rate_sensor', ['n2', 'n3'])
component('BaseTemperature', 'temperature_source', ['n2'], temperature=373.15)
component('AmbientTemperature', 'temperature_source', ['n1'], temperature=293.15)
thickness_m = length_m / (2 * segments)
for n in range(3, 21):
    component(f'Conduction_n{n}', 'conductive_heat_transfer', [f'n{n}', f'n{n + 1}'],
              area=area_m2, thickness=thickness_m, th_cond=80.2)
for k in range(1, segments + 1):
    node = f'n{2 * k + 2}'
    component(f'ThermalMass{k}', 'thermal_mass', [node], mass=mass_kg / segments, sp_heat=447.0, T=293.15)
    component(f'ConvectionCyl{k}', 'convective_heat_transfer', [node, 'n1'],
              area=cylinder_area_m2 / segments, heat_tr_coeff=32.1)
component('ConvectionEnd', 'convective_heat_transfer', ['n21', 'n1'], area=area_m2, heat_tr_coeff=32.1)
open('cases/iron_rod_segmented.toml', 'w', encoding='utf-8', newline='\n').write('\n'.join(lines))
print('written', len(lines), 'lines')
