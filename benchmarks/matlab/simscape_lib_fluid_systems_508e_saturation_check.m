% 508e: Two-Phase Fluid Properties (2P) 블록에 넣은 Nuri R-134a 표의 포화 값 확인.
% 압력 0.5 MPa 저장조 (건도 0.5)에 포화 물성 센서 (2P)를 달아 출력 포트 값을 읽는다.
% R2026a에서 이 설정의 출력은 4개다: 포화 액 온도, 포화 증기 온도 [K], 포화 액 밀도, 포화 증기 밀도 [kg/m^3].
% (에너지 측정을 켜도 출력 수가 늘지 않았다. 포화 엔탈피는 열교환기 simlog의 h_sat_liq, h_sat_vap로 비교한다.)
% 2026-12-24 결과: 288.835825544 K, 288.835825544 K, 1240.86708125, 24.2204810329.
% Nuri two_phase_predefined_fluid(:r134a), p = 0.5 MPa: T_sat 288.835825544172 K, ρ_l 1240.867081253662, ρ_v 24.220481032941485 (12자리 같음).
simscape_lib_fluid_systems_508e_setup;
mdl = 'sat508e_m';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
load_system(mdl);
add_block('nesl_utility/Solver Configuration', [mdl '/S']);
add_block('fl_lib/Two-Phase Fluid/Elements/Reservoir (2P)', [mdl '/R'], 'pressure_atmospheric', 'false', ...
    'reservoir_pressure', '0.5', 'reservoir_pressure_unit', 'MPa', 'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.Quality', 'reservoir_quality', '0.5');
add_block('fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)', [mdl '/P']);
twop = evalin('base', 'HX8E_2PSET');
set_param([mdl '/P'], twop{:});
labels = {'SaturatedEnthalpy', 'SaturatedDensity'};
for k = 1:2
    name = sprintf('N%d', k);
    add_block(sprintf('fl_lib/Two-Phase Fluid/Sensors/Saturation\nProperties Sensor\n(2P)'), [mdl '/' name], ...
        'temperature_measure', 'true', 'energy_measure', ['foundation.enum.EnergyMeasurement.' labels{1}], ...
        'density_measure', ['foundation.enum.DensityMeasurement.' labels{2}]);
end
ph = @(b) get_param([mdl '/' b], 'PortHandles');
r = ph('R'); s = ph('S'); p = ph('P'); n1 = ph('N1');
add_line(mdl, r.LConn(1), s.RConn(1), 'autorouting', 'off');
add_line(mdl, r.LConn(1), p.RConn(1), 'autorouting', 'off');
add_line(mdl, r.LConn(1), n1.LConn(1), 'autorouting', 'off');
delete_block([mdl '/N2']);
outs = numel(n1.RConn);
for k = 1:outs
    add_block('nesl_utility/PS-Simulink Converter', sprintf('%s/C%d', mdl, k));
    add_block('simulink/Sinks/To Workspace', sprintf('%s/W%d', mdl, k), 'VariableName', sprintf('Y%d', k), 'SaveFormat', 'Array');
    c = ph(sprintf('C%d', k));
    add_line(mdl, n1.RConn(k), c.LConn(1), 'autorouting', 'off');
    add_line(mdl, sprintf('C%d/1', k), sprintf('W%d/1', k));
end
set_param(mdl, 'StopTime', '1', 'SimscapeLogType', 'all');
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
fprintf('포화 물성 센서 출력 %d개 (포트 순서대로, SI 단위):\n', outs);
for k = 1:outs
    y = out.(sprintf('Y%d', k));
    fprintf('  R%d = %.12g\n', k, y(end));
end
close_system(mdl, 0);
