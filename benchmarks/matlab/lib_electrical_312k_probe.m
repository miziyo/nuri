function records = lib_electrical_312k_probe(output_folder, selected, tolerance_factor)
% 작업 312k: 동기기 계자 회로, 기계 측정 블록 3종, 단순 유도 전동기, DC Cable을 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312k_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312k_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312k_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9, AbsTol 1e-11. Simscape 국소 풀이기는 쓰지 않는다. 모델은 simscape_record_tools.m으로 만든다.
% 결과 설명: docs/problems/312k-pc-probe.md
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
T = simscape_record_tools();
cases = [field_cases(T); machine_cases(T); motor_cases(T); cable_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
end

% 사례 하나: name, blocks, stop_s, steps, read (기록 → 표). read는 (기록 log, 출력 yout)을 받아 {이름, 열; ...}를 돌려준다.
function spec = make_case(name, blocks, stop_s, steps, read)
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'read', read);
end

function data = record(T, spec, output_folder, factor)
model = T.model('k312_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
% 케이블은 지연 연산을 쓰므로 지연 기록의 메모리 한도 [kB]를 올린다.
set_param([model '/Solver'], 'DelaysMemoryBudget', '1000000');
set_param(model, 'RelTol', num2str(1e-9*factor, 17), 'AbsTol', num2str(1e-11*factor, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'nuri_log', 'SimscapeLogLimitData', 'off', 'SimscapeLogToSDI', 'off');
result = sim(model, 'TimeOut', 300);
outputs_y = [];   % 출력 신호가 없는 모델 (케이블)도 있다.
if any(strcmp(result.who, 'yout')), outputs_y = result.yout; end
columns = [{'t_s', result.tout(:)}; spec.read(result.nuri_log, outputs_y)];
data = [columns{:,2}];
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312k_' spec.name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(columns(:,1)', ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end

function values = volts(node), values = node.v.series.values('V'); end
function values = amps(node), values = node.i.series.values('A'); end

% ---------------------------------------------------------------------------------------------------------------
% 1. 동기기 계자 회로, 단독. 포트: L = [Efd (입력 신호), Ifd (출력 신호)], R = [fd+, fd−]. 블록 기본값.
% 0.5 Ω + 0.1 H 부하. Efd = 1.5 + 0.5 sin(2π·20 t) (SI면 V, pu면 1).
% 동기기와 함께 쓰는 사례는 machine_cases의 measure_round_rotor다 (열 v_fd_V, i_fd_A, o1 = Efd, o2 = Ifd).
function cases = field_cases(T)
cases = {};
for unit = {'si', 'pu'}
  suffix = 'pu';
  if strcmp(unit{1}, 'si'), suffix = 'A'; end
  blocks = {{'Field', 'ee_lib/Electromechanical/Synchronous/Synchronous Machine~Field Circuit', ...
             {'unit_option', ['ee.enum.unit.' unit{1}]}, {'L1', 'efd', 'L2', 'y1', 'R1', 'fdp', 'R2', 'ground'}}
            T.sine_signal('Command', 'efd', 0.5, 1.5, 20, 0); T.resistor('Load', 'fdp', 'coil', 0.5)
            T.inductor('Coil', 'coil', 'ground', 0.1, 0)};
  read = @(log, y) {['Ifd_out_' suffix], y(:,1); 'v_fd_V', volts(log.Load) + volts(log.Coil); 'i_fd_A', amps(log.Load)};
  cases{end+1, 1} = make_case(['field_alone_' unit{1}], blocks, 0.1, 1000, read); %#ok<AGROW>
end
end

% ---------------------------------------------------------------------------------------------------------------
% 2. 측정 블록. 기계의 pu 포트 (벡터) → 측정 블록 (출력 번호마다 하나씩). 기계는 블록 기본값, 확장 포트.
% 회전자는 일정한 속도로 돈다. 상마다 다른 부하 (또는 다른 전압)와 중성점 0.1 Ω으로 영상 성분도 만든다.
% 열: 단자 전압 (접지 기준), 중성점 전압, 단자 전류 (동기기는 나가는 방향, 유도기는 들어가는 방향), 축 속도, 축 토크 (R로 들어감), 출력 o1, o2, ...
%   round_rotor: 555 MVA, 24 kV, 60 Hz. 계자 회로 블록 (pu)으로 Efd 1 → 1.5 (0.05 s). 정격 무부하 자속에서 시작. 속도 0.95 pu.
%   simplified: 기본값. E = 20 kV → 25 kV (0.05 s). 속도 0.95 pu.
%   induction: 농형, 15 kVA, 220 V. Y 결선. 상 전압 최대 180, 160, 200 V, 직렬 0.1 Ω. 속도 0.9 pu.
function cases = machine_cases(T)
A = 'ee_lib/Electromechanical/Asynchronous/';
Y = 'ee_lib/Electromechanical/Synchronous/';
expanded = {'port_option', 'ee.enum.threePhasePort.expanded'};
start = [{'initialization_option', 'ee.enum.sm.initialization.mechanical'}, T.high_target('pu_psid', 1), T.high_target('pu_psi1d', 1), ...
    T.high_target('pu_psifd', (1.66 + 0.165)/1.66), T.high_target('pu_psiq', 0), T.high_target('pu_psi1q', 0), ...
    T.high_target('pu_psi2q', 0), T.high_target('angular_position_diff', 0)];
neutral = T.resistor('Rn', 'n', 'ground', 0.1);
loads = {T.resistor('Ra', 'a', 'ground', 1.5); T.resistor('Rb', 'b', 'ground', 2); T.resistor('Rc', 'c', 'ground', 2.5)};

round_rotor = [{{'M', [Y 'Synchronous Machine~Round Rotor'], [expanded, start], ...
                 {'L1', 'fdp', 'L2', 'ground', 'L3', 'r', 'L4', 'mground', 'R1', 'pu', 'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'n'}}
                {'Field', [Y 'Synchronous Machine~Field Circuit'], {'unit_option', 'ee.enum.unit.pu'}, {'L1', 'efd', 'R1', 'fdp', 'R2', 'ground'}}
                T.step_signal('Command', 'efd', 0.05, 1, 1.5); neutral}; loads; drive(2*pi*60*0.95)
               meters([Y 'Synchronous Machine~Measurement'], 19)];
simplified = [{{'M', [Y 'Simplified~Synchronous Machine'], [expanded, {'nPolePairs', '1'}], ...
                {'L1', 'emf', 'L2', 'r', 'L3', 'mground', 'R1', 'pu', 'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'n'}}
               T.step_signal('Command', 'emf', 0.05, 20e3, 25e3); neutral}; loads; drive(2*pi*60*0.95)
              meters([Y 'Simplified~Synchronous Machine~Measurement'], 20)];
induction = [{{'M', [A 'Induction Machine~Squirrel Cage'], [expanded, {'connection_option', 'ee.enum.Connection.wye'}], ...
               {'L1', 'r', 'L2', 'mground', 'R1', 'pu', 'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'n', 'R6', 'n', 'R7', 'n'}}; neutral}
             sources(T); drive(2*pi*60*0.9); meters([A 'Induction Machine~Measurement'], 16)];
reading = @(log, y) [phase_columns(log); {'n_rad_s', log.W.w.series.values('rad/s'); 'torque_R_Nm', -log.W.t.series.values('N*m')}; outputs(y)];
field = @(log, y) [{'v_fd_V', volts(log.M.fd_p); 'i_fd_A', log.M.ifd.series.values('A')}; reading(log, y)];
cases = {make_case('measure_round_rotor', round_rotor, 0.1, 1000, field)
         make_case('measure_simplified', simplified, 0.1, 1000, reading)
         make_case('measure_induction', induction, 0.1, 1000, reading)};
end

function columns = phase_columns(log)
columns = {};
for phase = 'abc', columns = [columns; {['v_' phase '_V'], terminal(log, phase)}]; end %#ok<AGROW>
columns = [columns; {'v_n_V', volts(log.Rn)}];
for phase = 'abc', columns = [columns; {['i_' phase '_A'], amps(log.(['R' phase]))}]; end %#ok<AGROW>
end

% 동기기의 부하 저항은 단자에서 접지로, 유도기의 직렬 저항은 전원에서 단자로 이어진다.
function values = terminal(log, phase)
resistor = log.(['R' phase]);
if any(strcmp(fieldnames(log), ['V' phase]))
  values = volts(resistor.n);
else
  values = volts(resistor.p);
end
end

function columns = outputs(y)
columns = cell(size(y, 2), 2);
for k = 1:size(y, 2), columns(k,:) = {sprintf('o%d', k), y(:,k)}; end
end

function blocks = meters(library, count)
blocks = cell(count, 1);
for k = 1:count, blocks{k} = {sprintf('Meter%d', k), library, {'output_idx', num2str(k)}, {'L1', 'pu', 'R1', sprintf('y%d', k)}}; end
end

function blocks = drive(speed_rad_s)
blocks = {{'MG', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'mground'}}
          {'W', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'r', 'R1', 'speed', 'R2', 'mground'}}
          {'Speed', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', num2str(speed_rad_s, 17), 'constant_unit', 'rad/s'}, {'R1', 'speed'}}};
end

function blocks = sources(T)
amplitude_V = [180 160 200];
blocks = {};
for k = 1:3
  phase = char('a' + k - 1);
  blocks = [blocks; {{['V' phase], 'fl_lib/Electrical/Electrical Sources/AC Voltage Source', {'amp', num2str(amplitude_V(k)), ...
      'shift', num2str(-120*(k - 1)), 'shift_unit', 'deg', 'frequency', '60', 'frequency_unit', 'Hz'}, {'L1', ['s' phase], 'R1', 'ground'}}
      T.resistor(['R' phase], ['s' phase], phase, 0.1)}]; %#ok<AGROW>
end
end

% ---------------------------------------------------------------------------------------------------------------
% 3. 단순 유도 전동기. 전기 단자가 없다. 전원 (200 V 선간 실효값, 60 Hz)은 매개변수 V, w다.
% 포트: L = [wm, s, R], R = [W, VAR, C]. 블록 기본값, 0 rpm에서 기동. 부하 토크 T_load는 0.05 s에 걸린다 (회전을 막는 방향).
function cases = motor_cases(T)
load_Nm = struct('motor_load0', 0, 'motor_load0p2', 0.2);
names = fieldnames(load_Nm);
cases = {};
for k = 1:numel(names)
  blocks = {{'M', 'ee_lib/Electromechanical/Asynchronous/Simplified Induction~Motor', {}, ...
             {'L1', 'y1', 'L2', 'y2', 'L3', 'r', 'R1', 'y3', 'R2', 'y4', 'R3', 'mground'}}
            {'MG', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'mground'}}
            {'Load', 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', {}, {'L1', 'mground', 'R1', 'torque', 'R2', 'r'}}
            T.step_signal('Torque', 'torque', 0.05, 0, load_Nm.(names{k}))};
  read = @(log, y) {'wm_rad_s', y(:,1); 'slip', y(:,2); 'W', y(:,3); 'VAR', y(:,4); 'torque_electric_Nm', log.M.motor_torque.Torque.series.values; ...
      'loss_W', log.M.motor_torque.Loss.series.values; 'torque_load_Nm', abs(log.Load.t.series.values('N*m'))};
  cases{end+1, 1} = make_case(names{k}, blocks, 0.5, 2000, read); %#ok<AGROW>
end
end

% ---------------------------------------------------------------------------------------------------------------
% 4. DC Cable. 단극 (케이블 하나), 기본값. 포트: L = [c+, s+, a+], R = [c−, s−, a−] (심선, 시스, 외장). 처음 상태는 0이다.
% 분할 수를 정하는 매개변수는 없다. 그래서 길이를 바꾼 사례를 넣었다.
%   cable_100km, cable_50km: 심선에 1 kV 계단 (0.1 ms). 심선 끝 100 Ω. 시스와 외장은 양 끝 접지.
%   cable_bonded: 100 km, 시스와 외장을 양 끝에서 5 Ω, 10 Ω으로 접지.
%   cable_step_<c|s|a>: 100 km. 한 도체의 + 끝에만 1 V 계단 (0.1 ms). 나머지 다섯 끝은 접지. 어드미턴스 행렬을 찾는 탐침이다.
function cases = cable_cases(T)
rest = {'s1', 'ground', 'a1', 'ground', 's2', 'ground', 'a2', 'ground'};
load_block = T.resistor('Load', 'c2', 'ground', 100);
cases = {cable_case(T, 'cable_100km', 100, 1000, 'c1', rest, {load_block}, 10e-3)
         cable_case(T, 'cable_50km', 50, 1000, 'c1', rest, {load_block}, 10e-3)
         cable_case(T, 'cable_bonded', 100, 1000, 'c1', {}, {load_block; T.resistor('S1', 's1', 'ground', 5); T.resistor('A1', 'a1', 'ground', 10)
             T.resistor('S2', 's2', 'ground', 5); T.resistor('A2', 'a2', 'ground', 10)}, 10e-3)};
ends = {'c1', 's1', 'a1', 'c2', 's2', 'a2'};
for k = 1:3
  grounded = {};
  for j = setdiff(1:6, k), grounded = [grounded, {ends{j}, 'ground'}]; end %#ok<AGROW>
  cases{end+1, 1} = cable_case(T, ['cable_step_' ends{k}(1)], 100, 1, ends{k}, grounded, {}, 10e-3); %#ok<AGROW>
end
end

function spec = cable_case(T, name, length_km, step_V, driven, replaced, extra, stop_s)
nodes = {'c1', 's1', 'a1', 'c2', 's2', 'a2'};
for k = 1:2:numel(replaced), nodes{strcmp(nodes, replaced{k})} = replaced{k+1}; end
ports = {'L1', nodes{1}, 'L2', nodes{2}, 'L3', nodes{3}, 'R1', nodes{4}, 'R2', nodes{5}, 'R3', nodes{6}};
blocks = [{{'Cable', 'ee_lib/Passive/Lines/DC Cable', {'len', num2str(length_km)}, ports}
           T.step_signal('Step', 'u', 1e-4, 0, step_V); T.voltage_source('Source', 'u', driven)}; extra];
labels = {'c', 's', 'a'};
read = @(log, y) [split(log.Cable.Vp, 'v1_', labels, 'V'); split(log.Cable.Vn, 'v2_', labels, 'V')
                  split(log.Cable.Ip, 'i1_', labels, 'A'); split(log.Cable.In, 'i2_', labels, 'A')];
spec = make_case(name, blocks, stop_s, 5000, read);
end

function columns = split(node, prefix, labels, unit)
values = node.series.values(unit);
columns = cell(3, 2);
for k = 1:3, columns(k,:) = {[prefix labels{k} '_' unit], values(:,k)}; end
end
