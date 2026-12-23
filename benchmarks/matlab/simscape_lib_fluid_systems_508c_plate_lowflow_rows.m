% 508c-1b: Plate Heat Exchanger (TL-TL) 쪽 1 작은 유량 훑기 (Martin 기본, Colburn). 쪽 2는 0.1 kg/s로 둔다.
% 정지 시간과 회로는 simscape_lib_fluid_systems_508c_plate_rows.m과 같다.
simscape_lib_fluid_systems_508c_setup;
base = struct('blk', 'Thermal Liquid/Plate Heat Exchanger (TL-TL)', 'med', {{'TL', 'TL'}}, 'params', {{}}, 'm', [0.1 -0.1], ...
    'T', [333.15 293.15], 'p', [0.101325 0.101325], 'dp', [0.01 0.01], 'RH', [0 0], 'stop', 3000, 'nuri_ma', false);
E = 'fluids.heat_exchangers.enum.';
stopf = @(m, N) max(3000, 25 * 33 * (N / 25) / min(abs(m)));
T0 = [333.15 293.15];
colb = {'plate_heat_coeff_spec_TL1', [E 'PlateHeatCoeffSpec.Colburn'], 'plate_heat_coeff_spec_TL2', [E 'PlateHeatCoeffSpec.Colburn']};
sweep = [0.005 0.0075 0.01 0.015 0.02 0.03 0.04 0.05];
rows = {};
for m = sweep
    rows(end+1, :) = {sprintf('martin_m1=%g', m), {}, [m -0.1], T0, [0 0], stopf(m, 25)}; %#ok<SAGROW>
end
for m = sweep
    rows(end+1, :) = {sprintf('colburn_m1=%g', m), colb, [m -0.1], T0, [0 0], stopf(m, 25)}; %#ok<SAGROW>
end
simscape_lib_fluid_systems_508c_batch(base, rows, 'r508c_plate_lowflow.csv');
