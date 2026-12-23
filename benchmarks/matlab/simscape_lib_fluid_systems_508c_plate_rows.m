% 508c-1: Plate Heat Exchanger (TL-TL) 탐침 행.
simscape_lib_fluid_systems_508c_setup;
base = struct('blk', 'Thermal Liquid/Plate Heat Exchanger (TL-TL)', 'med', {{'TL', 'TL'}}, 'params', {{}}, 'm', [0.1 -0.1], ...
    'T', [333.15 293.15], 'p', [0.101325 0.101325], 'dp', [0.01 0.01], 'RH', [0 0], 'stop', 3000, 'nuri_ma', false);
E = 'fluids.heat_exchangers.enum.';
% 정지 시간: 쪽마다 액체 질량 약 33 kg × (판 수/25). 가장 느린 쪽 체류 시간의 25배, 최소 3000 s.
stopf = @(m, N) max(3000, 25 * 33 * (N / 25) / min(abs(m)));
T0 = [333.15 293.15];
rows = {};
add = @(tag, prm, m, T, N) {tag, prm, m, T, [0 0], stopf(m, N)};
rows(end+1, :) = add('default', {}, [0.1 -0.1], T0, 25);
sweep = [0.005 0.01 0.02 0.05 0.1 0.2 0.5 1 2 5];
for m = sweep
    rows(end+1, :) = add(sprintf('m1=%g_m2=0.1', m), {}, [m -0.1], T0, 25); %#ok<*SAGROW>
end
for m = sweep
    rows(end+1, :) = add(sprintf('m1=0.1_m2=%g', m), {}, [0.1 -m], T0, 25);
end
combo = [0.3 0.3; 1 1; 3 3; 0.3 1; 1 0.3; 0.1 3; 3 0.1];
for i = 1:size(combo, 1)
    rows(end+1, :) = add(sprintf('m1=%g_m2=%g', combo(i, 1), combo(i, 2)), {}, [combo(i, 1) -combo(i, 2)], T0, 25);
end
rows(end+1, :) = add('reverse_m1<0', {}, [-0.1 -0.1], T0, 25);
rows(end+1, :) = add('reverse_both', {}, [-0.1 0.1], T0, 25);
rows(end+1, :) = add('T=353/283', {}, [0.1 -0.1], [353.15 283.15], 25);
rows(end+1, :) = add('T=353/283_m=1/1', {}, [1 -1], [353.15 283.15], 25);
colb = {'plate_heat_coeff_spec_TL1', [E 'PlateHeatCoeffSpec.Colburn'], 'plate_heat_coeff_spec_TL2', [E 'PlateHeatCoeffSpec.Colburn']};
fric = {'plate_pressure_loss_spec_TL1', [E 'PlatePressureLossSpec.FrictionFactor'], 'plate_pressure_loss_spec_TL2', [E 'PlatePressureLossSpec.FrictionFactor']};
for m = [0.01 0.1 1 5]
    rows(end+1, :) = add(sprintf('colburn_m1=%g', m), colb, [m -0.1], T0, 25);
end
for m = [0.01 0.1 1 5]
    rows(end+1, :) = add(sprintf('friction_m1=%g', m), fric, [m -0.1], T0, 25);
end
rows(end+1, :) = add('parallel', {'flow_arrangement', [E 'PlateFlowArrangement.Parallel']}, [0.1 -0.1], T0, 25);
rows(end+1, :) = add('parallel_m=1/1', {'flow_arrangement', [E 'PlateFlowArrangement.Parallel']}, [1 -1], T0, 25);
rows(end+1, :) = add('plate_resistance_on', {'plate_thermal_resistance', 'true'}, [0.1 -0.1], T0, 25);
rows(end+1, :) = add('plate_resistance_on_m=1/1', {'plate_thermal_resistance', 'true'}, [1 -1], T0, 25);
rows(end+1, :) = add('fouling=0', {'fouling_factor_TL1', '0', 'fouling_factor_TL2', '0'}, [0.1 -0.1], T0, 25);
rows(end+1, :) = add('fouling=0_m=1/1', {'fouling_factor_TL1', '0', 'fouling_factor_TL2', '0'}, [1 -1], T0, 25);
rows(end+1, :) = add('plates=10', {'plate_num', '10'}, [0.1 -0.1], T0, 10);
rows(end+1, :) = add('plates=50', {'plate_num', '50'}, [0.1 -0.1], T0, 50);
for ang = [30 45 60]
    chev = {'plate_corrugation_spec', [E 'PlateCorrugationSpec.ChevronGeometry'], 'plate_chevron_angle', num2str(ang)};
    rows(end+1, :) = add(sprintf('chevron=%g', ang), chev, [0.1 -0.1], T0, 25);
    rows(end+1, :) = add(sprintf('chevron=%g_m=1/1', ang), chev, [1 -1], T0, 25);
end
simscape_lib_fluid_systems_508c_batch(base, rows, 'r508c_plate.csv');
