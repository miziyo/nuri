function results = motor_meter_start(output_folder)
% MOTOR_METER_START   일정한 각속도로 돌리는 PMSM을 세 저항의 Y 결선에 잇는다.
% 전류의 초기 목표는 끈다. 고저항 전압 측정과 일반 부하의 초기 해를 구분한다.
% 호출 예  motor_meter_start(tempname)
if nargin == 0
    output_folder = tempname;
end
if ~isfolder(output_folder)
    mkdir(output_folder);
end
tools = simscape_record_tools();
% 이름, 측정 저항 [Ω], 기계 각속도 [rad/s], 기계각 [rad]
cases = {'high', 1e10, 7, 0; 'reverse', 8e9, -12, 0.21; 'medium', 1e6, 2, -0.1; 'load', 10, 7, 0};
results = struct();
for index = 1:size(cases, 1)
    name = cases{index, 1};
    if isfile(fullfile(output_folder, [name '.csv']))
        error('출력 파일이 이미 있습니다. 새 폴더를 지정하세요.');
    end
end
for index = 1:size(cases, 1)
    name = cases{index, 1};
    results.(name) = solve_meter(tools, output_folder, cases{index, :});
end
end

function data = solve_meter(tools, folder, name, resistance, speed, angle)
settings = {'port_option', 'ee.enum.threePhasePort.expanded', ...
    'axes_param', 'ee.enum.rotorangle.daxis', 'zero_sequence', 'ee.enum.park.zerosequence.include', ...
    'nPolePairs', '4', 'pmflux_param', 'ee.enum.pmflux.fluxlinkage', 'pm_flux_linkage', '0.072', ...
    'stator_param', 'ee.enum.statorparam.LdLqL0', 'Ld', '0.001', 'Lq', '0.002', 'L0', '0.0004', ...
    'Rs', '0.28', 'J', '0.02', 'lam', '0.001', 'i_d_specify', 'off', 'i_q_specify', 'off', ...
    'angular_position_specify', 'on', 'angular_position_priority', 'High', ...
    'angular_position', num2str(angle, 17), 'angular_position_unit', 'rad', ...
    'angular_velocity', '0', 'angular_velocity_unit', 'rad/s', ...
    'angular_velocity_specify', 'on', 'angular_velocity_priority', 'None'};
terminals = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'n', 'R1', 'shaft', 'R2', 'rground'};
blocks = {
    {'Machine', 'ee_lib/Electromechanical/Permanent Magnet/PMSM', settings, terminals}
    {'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}
    {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, ...
        {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}
    tools.constant_signal('Speed', 'speed', speed)
    tools.resistor('RA', 'a', 'n', resistance)
    tools.resistor('RB', 'b', 'n', resistance)
    tools.resistor('RC', 'c', 'n', resistance)
    tools.resistor('Earth', 'n', 'ground', 1e7)
    tools.voltage_between('VA', 'a', 'n', 'y1')
    tools.voltage_between('VB', 'b', 'n', 'y2')
    tools.voltage_between('VC', 'c', 'n', 'y3')
    };
spec = struct('blocks', {blocks}, 'stop_s', 0.05, 'steps', 100);
[~, key] = fileparts(tempname);
model = tools.model('meter_', key, @(unused) spec, 1);
cleanup = onCleanup(@() close_system(model, 0));
set_param([model '/Solver'], 'ResidualTolerance', '1e-9');
set_param(model, 'Solver', 'daessc', 'RelTol', '1e-9', 'AbsTol', '1e-9', ...
    'AutoScaleAbsTol', 'off', 'MaxStep', 'auto', 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 60);
currents = result.simlog.Machine.i_q.series.values('A');
fprintf('i_q(0) = %.9g A\n', currents(1));
data = [result.tout(:), result.yout];
if ~isequal(size(data), [101, 4]) || any(~isfinite(data(:))) || data(1, 1) ~= 0
    error('시작 시각, 표본 수 또는 전압이 올바르지 않습니다.');
end
file = fopen(fullfile(folder, [name '.csv']), 'w');
if file < 0
    error('결과를 저장할 수 없습니다.');
end
close_file = onCleanup(@() fclose(file));
fprintf(file, 't_s,va_V,vb_V,vc_V\n');
fprintf(file, '%.17g,%.17g,%.17g,%.17g\n', data');
fprintf('%s  t=0  %.9g  %.9g  %.9g V\n', name, data(1, 2:4));
end
