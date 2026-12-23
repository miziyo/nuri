function results = lib_electrical_312i_probe(output_folder, selected, tolerance_factor)
% 작업 312i: S-R Latch, D Flip-Flop의 전환 규칙과 6상 동기기를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312i_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312i_probe(output_folder, selected) -> 고른 묶음만 쓴다 ({'L','F','M'})
%   tolerance_factor는 동기기의 허용 오차에 곱하는 수다 (기록 변화를 잴 때 0.1을 준다).
% 파일 이름: simscape_lib_electrical_312i_probe_<사례>.csv (L, F), simscape_lib_electrical_synchronous_machine_six_phase_<S1|S2>.csv (M).
% 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% L, F의 블록: 기본값에서 V_IL 2 V, V_IH 3 V, V_OL 0.1 V, V_OH 5 V, 전파 지연 1 µs, 입력 용량 0, R_out 25 Ω. 출력마다 부하 10 kΩ.
% L, F의 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 풀이기가 멈춘 모든 시각을 쓴다 (보간 없음). 국소 풀이기는 쓰지 않는다.
% 결과 설명: docs/problems/312i-pc-latch-probe.md
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2 || isempty(selected), selected = {'L', 'F', 'M'}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
results = struct();
if any(strcmp(selected, 'L')), results = latch_cases(output_folder, results); end
if any(strcmp(selected, 'F')), results = flip_flop_cases(output_folder, results); end
if any(strcmp(selected, 'M')), results = machine_cases(output_folder, results, tolerance_factor); end
end

% ---------------------------------------------------------------------------------------------------------------
% L. S-R Latch. 처음 Q = 0.
function results = latch_cases(output_folder, results)
% S를 0 → 5 V로 올린다. R은 일정하다.
slopes = [1 10 100 1000];     % V/ms
held_R = [0 1.0 1.5 1.9];     % V
for r = held_R
  for s = slopes
    ramp_s = 5/(s*1e3);
    stop_s = ramp_s + 20e-6;
    name = sprintf('sr_S_ramp_%dVpms_R%s', s, number_text(r));
    S = [0 0; ramp_s 5; stop_s 5];
    R = [0 r; stop_s r];
    results.(name) = record(output_folder, name, 'S-R Latch', {}, S, R, stop_s);
  end
end
% S를 유지하고 R을 5 → 0 V로 내린다 (10 V/ms). S는 시작부터 정한 값이다.
for s = [2.4 2.5 2.6 2.8]
  stop_s = 0.6e-3;
  name = sprintf('sr_R_fall_S%s', number_text(s));
  results.(name) = record(output_folder, name, 'S-R Latch', {}, [0 s; stop_s s], [0 5; 0.5e-3 0; stop_s 0], stop_s);
end
% 규칙 확인용: 173의 S4 사인 입력. 문턱과 출력 수준이 기본인 것과 바꾼 것.
S = struct('phase', 0.3, 'frequency_Hz', 2.5e3);
R = struct('phase', 1.0, 'frequency_Hz', 1.5e3);
results.sr_sine = record(output_folder, 'sr_sine', 'S-R Latch', {}, S, R, 1.6e-3);
results.sr_sine_VIL1_VOH4 = record(output_folder, 'sr_sine_VIL1_VOH4', 'S-R Latch', {'V_IL', '1', 'V_OH', '4'}, S, R, 1.6e-3);
end

% ---------------------------------------------------------------------------------------------------------------
% F. D Flip-Flop. D는 일정하다. 클록은 5 → 0 → 5 V (10 V/ms)다.
function results = flip_flop_cases(output_folder, results)
for edge = {'falling', 'rising'}
  parameters = {'edgeTrigger', ['ee.enum.ic.edgeTrigger.' edge{1}]};
  for d = [0 1 2 2.4 2.5 2.6 3 5]
    stop_s = 1.1e-3;
    name = sprintf('dff_%s_D%s', edge{1}, number_text(d));
    clock = [0 5; 0.5e-3 0; 1.0e-3 5; stop_s 5];
    results.(name) = record(output_folder, name, 'D Flip-Flop', parameters, [0 d; stop_s d], clock, stop_s);
  end
  % 사인 입력: 이름, D의 위상 [rad]과 주파수 [Hz], 클록의 위상과 주파수, 바꾸는 매개변수.
  waves = {
    'sine', 0.3, 2.5e3, 1.0, 3.7e3, {}
    'sine_VIL1', 0.3, 2.5e3, 1.0, 3.7e3, {'V_IL', '1'}
    'sine_VIH4', 0.3, 2.5e3, 1.0, 3.7e3, {'V_IH', '4'}
    'sine_VOH4', 0.3, 2.5e3, 1.0, 3.7e3, {'V_OH', '4'}
    'sine_CIN5p', 0.3, 2.5e3, 1.0, 3.7e3, {'C_IN', '5'}
    'sine_hold50', 0.3, 2.5e3, 1.0, 3.7e3, {'tHold', '50', 'tSetup', '200'}
    'sine_new1', 2.7, 4.1e3, 0.4, 2.3e3, {}
    'sine_new2', -0.6, 1.7e3, 2.2, 5.3e3, {'V_IL', '1.4'}
    'sine_new3', 4.0, 6.1e3, -2.0, 4.3e3, {}
    'sine_new4', -0.9, 3.3e3, -1.1, 5.9e3, {}
    'sine_new5', 5.0, 7.3e3, 0.8, 6.7e3, {'V_IH', '3.4'}
    'sine_new6', 3.5, 1.3e3, 3.9, 7.9e3, {}};
  for k = 1:size(waves, 1)
    name = sprintf('dff_%s_%s', edge{1}, waves{k,1});
    D = struct('phase', waves{k,2}, 'frequency_Hz', waves{k,3});
    clock = struct('phase', waves{k,4}, 'frequency_Hz', waves{k,5});
    results.(name) = record(output_folder, name, 'D Flip-Flop', [parameters, waves{k,6}], D, clock, 1.6e-3);
  end
end
end

% ---------------------------------------------------------------------------------------------------------------
% 사례 하나: 모델을 만들고 풀고 CSV를 쓴다. 입력 1, 2는 꺾은선 표 [시각, 전압] 또는
% 사인 (phase, frequency_Hz가 있는 구조체, 2.5 + 2.5 sin(2πft + phase) V)이다.
function data = record(output_folder, name, kind, parameters, first, second, stop_s)
data = [];
model = 'nuri_312i';
if bdIsLoaded(model), close_system(model, 0); end
cleanup = onCleanup(@() close_system(model, 0));
new_system(model);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'off');
ground = ports(model, 'G').LConn(1);
add_line(model, ports(model, 'Solver').RConn(1), ground);
add_block(['ee_lib/Integrated Circuits/Logic/' kind], [model '/U'], 'V_IL', '2', 'V_IH', '3', 'V_OL', '0.1', ...
    'V_OH', '5', 'C_IN', '0', 'R_OUT', '25', 'Delay_unit', 's', 'Delay', '1e-6', parameters{:});
device = ports(model, 'U');
driven_source(model, 'in1', first, device.LConn(1), ground);
driven_source(model, 'in2', second, device.LConn(2), ground);
for k = 1:numel(device.RConn)
  load_name = sprintf('load%d', k);
  add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/' load_name], 'R', '1e4');
  add_line(model, ports(model, load_name).LConn(1), device.RConn(k));
  add_line(model, ports(model, load_name).RConn(1), ground);
end
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'MaxStep', num2str(stop_s/2500, 17), 'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', ...
    'SimscapeLogLimitData', 'off', 'SimscapeLogToSDI', 'off', 'ReturnWorkspaceOutputs', 'on');
try
  result = sim(model, 'TimeOut', 300);
catch problem
  fprintf('실패 %s: %s\n', name, problem.getReport('extended', 'hyperlinks', 'off'));
  return
end
log = result.nuri_log;
time_s = log.in1.v.series.time;
data = table(time_s, log.in1.v.series.values('V'), log.in2.v.series.values('V'), log.load1.v.series.values('V'), ...
    'VariableNames', {'t_s', 'in1_V', 'in2_V', 'Q_V'});
if strcmp(kind, 'S-R Latch')
  data.source_V = log.U.rOUT.p.v.series.values('V');      % 출력 저항 앞의 원천 전압
else
  data.Qbar_V = log.load2.v.series.values('V');
  data.outputLogic = log.U.outputLogic.series.values;     % 저장된 논리 값 (0~1)
end
write_table(fullfile(output_folder, ['simscape_lib_electrical_312i_probe_' name '.csv']), data);
fprintf('%s: %d점\n', name, height(data));
end

function write_table(path, data)
file = fopen(path, 'w');
fprintf(file, '%s\n', strjoin(data.Properties.VariableNames, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, width(data)), ',') '\n'], table2array(data)');
fclose(file);
end

% ---------------------------------------------------------------------------------------------------------------
% M. 6상 동기기. 블록 기본값. 회전자는 t = 0부터 2π·60/2 rad/s로 돈다. 모든 자속과 회전자 각의 목표값은 0 (High)이다.
% 포트: LConn = [fd+, fd−, R, C], RConn = [ABC 묶음, XYZ 묶음, n1, n2] (영상 성분을 빼면 n1, n2가 없다).
% 부하의 중성점은 접지다. S2의 부하에는 상마다 1 mH가 직렬이다 (ABC 쪽만).
% 이 인덕터의 병렬 컨덕턴스는 1e-6 S다. 0이면 (영상 성분을 뺀 기계와 직렬이라) 풀이기 걸음이 멈춘다. 영향은 ωL·G = 4e-7이다.
% 풀이기: S1과 open은 ode15s, S2는 ode23t. RelTol 1e-9, AbsTol 1e-11.
% open은 기준값을 확인하는 무부하 기록이다 (CSV를 쓰지 않는다).
function results = machine_cases(output_folder, results, factor)
% 이름, 풀이기, 영상 성분, 각 정의, 계자 전압 [V], ABC 부하 [Ω, H], XYZ 부하 [Ω], 끝 시각 [s]
cases = {
  'S1', 'ode15s', 'include', 'daxis', 1.0, 1, 0, 2, 0.5
  'S2', 'ode23t', 'exclude', 'qaxis', 2.0, 1, 1e-3, 3, 0.5
  'open', 'ode15s', 'include', 'daxis', 1.0, 1e6, 0, 1e6, 60};
for k = 1:size(cases, 1)
  [data, log] = machine_case(factor, cases{k,2:end});
  results.(['six_phase_' cases{k,1}]) = data;
  results.(['six_phase_' cases{k,1} '_log']) = log;
  if ~strcmp(cases{k,1}, 'open')
    write_table(fullfile(output_folder, ['simscape_lib_electrical_synchronous_machine_six_phase_' cases{k,1} '.csv']), data);
  end
  fprintf('six_phase_%s: %d점\n', cases{k,1}, height(data));
end
end

function [data, log] = machine_case(factor, solver, zero_sequence, axes_definition, field_V, abc_Ohm, abc_H, xyz_Ohm, stop_s)
model = 'nuri_312i';
if bdIsLoaded(model), close_system(model, 0); end
cleanup = onCleanup(@() close_system(model, 0));
new_system(model);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'off');
ground = ports(model, 'G').LConn(1);
add_line(model, ports(model, 'Solver').RConn(1), ground);
targets = {};
for state = {'pu_psid1', 'pu_psiq1', 'pu_psid2', 'pu_psiq2', 'pu_psifd', 'pu_psikd', 'pu_psikq', 'angular_position_diff'}
  targets = [targets, {[state{1} '_specify'], 'on', [state{1} '_priority'], 'High', state{1}, '0'}]; %#ok<AGROW>
end
add_block(['ee_lib/Electromechanical/Synchronous/Synchronous Machine' newline '(Six-Phase)'], [model '/M'], ...
    'zero_sequence', ['ee.enum.park.zerosequence.' zero_sequence], 'axes_param', ['ee.enum.rotorangle.' axes_definition], ...
    'initialization_option', 'ee.enum.sm.transientinitialization.mechanical');
set_param([model '/M'], targets{:});
machine = ports(model, 'M');
add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', [model '/field'], 'v0', num2str(field_V, 17));
add_line(model, ports(model, 'field').LConn(1), machine.LConn(1));
add_line(model, ports(model, 'field').RConn(1), ground);
add_line(model, machine.LConn(2), ground);
% 축: 속도 원천 → 토크 센서 → R. C는 기계 접지.
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/MG']);
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/drive']);
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/torque_sensor']);
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/speed'], 'constant', num2str(2*pi*60/2, 17), 'constant_unit', 'rad/s');
drive = ports(model, 'drive');
housing = ports(model, 'MG').LConn(1);
add_line(model, machine.LConn(4), housing);
add_line(model, ports(model, 'speed').RConn(1), drive.RConn(1));
add_line(model, drive.RConn(2), housing);
add_line(model, drive.LConn(1), ports(model, 'torque_sensor').LConn(1));
add_line(model, ports(model, 'torque_sensor').RConn(1), machine.LConn(3));
if strcmp(zero_sequence, 'include')
  add_line(model, machine.RConn(3), ground);
  add_line(model, machine.RConn(4), ground);
end
star_load(model, machine.RConn(1), 'abc', abc_Ohm, abc_H, ground);
star_load(model, machine.RConn(2), 'xyz', xyz_Ohm, 0, ground);
step_s = stop_s/5000;
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', solver, 'RelTol', num2str(1e-9*factor, 17), ...
    'AbsTol', num2str(1e-11*factor, 17), 'MaxStep', num2str(step_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('(0:5000)*%.17g', step_s), 'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', ...
    'SimscapeLogLimitData', 'off', 'SimscapeLogToSDI', 'off', 'ReturnWorkspaceOutputs', 'on');
result = sim(model, 'TimeOut', 900);
log = result.nuri_log;
% 부하 전류는 기계에서 나가는 방향이다. 기계로 들어가는 전류는 부호를 바꾼 것이다.
into = @(name) -log.(name).i.series.values('A');
data = table(log.field.v.series.time, into('Ra'), into('Rb'), into('Rc'), into('Rx'), into('Ry'), into('Rz'), ...
    -log.field.i.series.values('A'), log.torque_sensor.t.series.values('N*m'), ...
    'VariableNames', {'t_s', 'i_a_A', 'i_b_A', 'i_c_A', 'i_x_A', 'i_y_A', 'i_z_A', 'i_fd_A', 'torque_R_Nm'});
end

% 묶음 포트 → 상 분리 → 상마다 R (+ L) → 접지. 저항의 이름은 R에 상 이름을 붙인 것이다.
function star_load(model, bundle, phases, resistance_Ohm, inductance_H, ground)
splitter = ['split_' phases];
add_block(['ee_lib/Connectors &' newline 'References/Phase Splitter'], [model '/' splitter]);
handles = ports(model, splitter);
add_line(model, bundle, handles.LConn(1));
for k = 1:3
  resistor = ['R' phases(k)];
  add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/' resistor], 'R', num2str(resistance_Ohm, 17));
  add_line(model, handles.RConn(k), ports(model, resistor).LConn(1));
  last = ports(model, resistor).RConn(1);
  if inductance_H > 0
    inductor = ['L' phases(k)];
    add_block('fl_lib/Electrical/Electrical Elements/Inductor', [model '/' inductor], 'l', num2str(inductance_H, 17), 'r', '0', 'g', '1e-6');
    add_line(model, last, ports(model, inductor).LConn(1));
    last = ports(model, inductor).RConn(1);
  end
  add_line(model, last, ground);
end
end

function text = number_text(value)
text = strrep(sprintf('%g', value), '.', 'p');
end

function handles = ports(model, name)
handles = get_param([model '/' name], 'PortHandles');
end

% 꺾은선 표 [시각, 값] 또는 사인을 따르는 전압원.
function driven_source(model, name, points, positive, ground)
add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', [model '/' name]);
if isstruct(points)
  add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/' name '_ps'], 'amplitude', '2.5', 'bias', '2.5', ...
      'frequency_SI', num2str(points.frequency_Hz, 17), 'frequency_SI_unit', 'Hz', 'phase', num2str(points.phase, 17), 'phase_unit', 'rad');
else
  table_signal(model, name, points);
end
source = ports(model, name); % LConn = +, RConn = [신호, −]
add_line(model, ports(model, [name '_ps']).RConn(1), source.RConn(1));
add_line(model, source.LConn(1), positive);
add_line(model, source.RConn(2), ground);
end

function table_signal(model, name, points)
add_block('simulink/Sources/From Workspace', [model '/' name '_table'], 'VariableName', mat2str(points, 17), ...
    'SampleTime', '0', 'Interpolate', 'on', 'ZeroCross', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', 'V');
add_line(model, [name '_table/1'], [name '_ps/1']);
end
