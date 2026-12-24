function records = lib_electrical_312p_probe(output_folder, selected, tolerance_factor)
% 작업 312p: Fuel Cell, Electrolyzer (ee_lib/Sources)를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312p_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312p_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312p_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9, AbsTol 1e-11. Simscape 국소 풀이기는 쓰지 않는다. 모델은 simscape_record_tools.m으로 만든다.
% 열은 블록의 시뮬레이션 기록(simlog)에서 읽는다. 적지 않은 파라미터는 블록 기본값이다.
% 결과 설명: docs/problems/312p-pc-probe.md
%
% 연료 전지 (전류의 양수는 + 단자에서 나가는 방향)
%   fc_simple_ramp:       Simplified. 0.001 A에서 15 A/s, 10 s.
%   fc_simple_small:      Simplified. 단자 전압 1000 V → 500 V (1 s). i0보다 작은 전류를 본다.
%   fc_simple_delay_step: Simplified, 지연 있음. 5 s에 20 A → 100 A.
%   fc_simple_delay_ramp: Simplified, 지연 있음. 0.001 A에서 10 A/s, 10 s.
%   fc_det_<조건>:        Detailed. 0.001 A에서 15 A/s, 10 s. 셀 온도는 온도원으로 고정한다. 조건은 detailed_conditions에 있다.
%   fc_det_delay_step:    Detailed, 지연 있음. 338.15 K. 5 s에 20 A → 100 A.
%   fc_det_heat:          Detailed. H 포트에서 200 W/K로 300 K 외기에 식힌다. 5 s에 20 A → 100 A.
% 전해조 (전류의 양수는 + 단자로 들어가는 방향)
%   el_ramp_T<280|298|350>: 0 V에서 20 kV까지 1 s. pH 모드는 상수.
%   el_step:              0 V → 5 kV (1 s) → 10 kV (3 s) → 1 kV (5 s).
%   el_negative:          −20 kV → 20 kV, 1 s.
%   el_efficiency:        10 kV, 온도 250 → 400 K, 효율 벡터 [0.5 0.6 0.75 0.8 0.9].
%   el_ph_volume:         10 kV를 5 s 동안 준 뒤 0 V. 6 s부터 물 부피를 1 → 3 m³로 늘린다.
%   el_ph_temperature:    10 kV를 5 s 동안 준 뒤 0 V. 6 s부터 온도를 260 → 400 K로 올린다.
%   el_dyn_ph:            동적 pH, 5 kV, 60 s.
%   el_dyn_purge:         동적 pH, 5 kV, 초기 pH 7. purge: 0 → 1 (6 s) → 0 (8 s) → 2 (10 s) → 0 (24 s).
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [fuel_cell_cases(T), electrolyzer_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
end

% 조건마다: 이름, 수소 압력 [bar], 공기 압력 [bar], 수소 유량 [l/min], 공기 유량 [l/min], 온도 [K], 블록 파라미터.
function conditions = detailed_conditions()
conditions = {'nominal',     1.5, 1,   600, 3000, 338.15, {}
              'cold',        1.5, 1,   600, 3000, 313.15, {}
              'pressurized', 2.5, 2,   600, 3000, 338.15, {}
              'lean',        1.5, 1,   600, 3000, 338.15, {'xH2', '80', 'xO2', '15'}
              'starved',     1.5, 1,   150, 3000, 338.15, {}
              'steam',       1.5, 1,   600, 3000, 383.15, {}};
end

function cases = fuel_cell_cases(T)
simple = {'model_fidelity', 'ee.enum.fuelcell.fidelity.simplified'};
delay = {'dyn', 'ee.enum.include.yes'};
simple_ports = {'R1', 'p', 'R2', 'ground'};
detailed_ports = {'L1', 'h', 'L2', 'p_fuel', 'L3', 'p_air', 'L4', 'q_fuel', 'L5', 'q_air', 'R1', 'p', 'R2', 'ground'};
load = {'Load', 'fl_lib/Electrical/Electrical Sources/Controlled Current Source', {}, {'L1', 'ground', 'R1', 'demand', 'R2', 'p'}};
terminal = T.voltage_source('Terminal', 'demand', 'p');
step = T.step_signal('Demand', 'demand', 5, 20, 100);
cell_ = @(parameters, ports) {'Cell', 'ee_lib/Sources/Fuel Cell', parameters, ports};
cases = {fuel_case('simple_ramp', {cell_(simple, simple_ports); load; ramp('Demand', 'demand', 1e-3, 15, 0)}, 10, 1000)
         fuel_case('simple_small', {cell_(simple, simple_ports); terminal; ramp('Demand', 'demand', 1000, -500, 0)}, 1, 1000)
         fuel_case('simple_delay_step', {cell_([simple delay], simple_ports); load; step}, 60, 3000)
         fuel_case('simple_delay_ramp', {cell_([simple delay], simple_ports); load; ramp('Demand', 'demand', 1e-3, 10, 0)}, 10, 1000)}';
conditions = detailed_conditions();
for k = 1:size(conditions, 1)
  c = conditions(k, :);
  blocks = [{cell_(c{7}, detailed_ports); load; ramp('Demand', 'demand', 1e-3, 15, 0)}; gas_blocks(c); {temperature_source('Heat', 'h', c{6})}];
  cases{end+1} = fuel_case(['det_' c{1}], blocks, 10, 1000); %#ok<AGROW>
end
nominal = conditions(1, :);
cases{end+1} = fuel_case('det_delay_step', [{cell_(delay, detailed_ports); load; step}; gas_blocks(nominal); {temperature_source('Heat', 'h', 338.15)}], 60, 3000);
convection = {'Convection', 'fl_lib/Thermal/Thermal Elements/Convective Heat Transfer', {'area', '1', 'heat_tr_coeff', '200'}, {'L1', 'h', 'R1', 'ambient'}};
cases{end+1} = fuel_case('det_heat', [{cell_({}, detailed_ports); load; step; convection}; gas_blocks(nominal); {temperature_source('Heat', 'ambient', 300)}], 600, 3000);
end

function blocks = gas_blocks(c)
constant = @(name, node, value, unit) {name, 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', num2str(value, 17), 'constant_unit', unit}, {'R1', node}};
blocks = {constant('PFuel', 'p_fuel', c{2}, 'bar'); constant('PAir', 'p_air', c{3}, 'bar')
          constant('QFuel', 'q_fuel', c{4}, 'l/min'); constant('QAir', 'q_air', c{5}, 'l/min')};
end

function block = temperature_source(name, node, value)
block = {name, 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature', num2str(value, 17)}, {'L1', node}};
end

function block = ramp(name, node, initial, slope, start_s)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', ...
         {'slope', num2str(slope, 17), 'initial_output', num2str(initial, 17), 'start_time', num2str(start_s, 17)}, {'R1', node}};
end

function spec = fuel_case(name, blocks, stop_s, steps)
detailed = strncmp(name, 'det_', 4);
columns = {'iFC', 'i_A', 'A'; 'vFC', 'v_V', 'V'; 'E', 'stack_V', 'V'; 'powerDissipated', 'dissipated_W', 'W'};
if detailed
  columns = [columns; {'temperature', 'T_K', 'K'; 'exhaust', 'exhaust_m3_per_s', 'm^3/s'; 'water', 'water_kg_per_s', 'kg/s'}];
end
spec = struct('name', ['fc_' name], 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'device', 'Cell', 'columns', {columns});
end

function cases = electrolyzer_cases(T)
dynamic = {'pH_option', 'ee.enum.electrolyzer.pH.dynamic'};
no_purge = T.constant_signal('Purge', 'purge', 0);
one_m3 = T.constant_signal('Volume', 'volume', 1);
warm = @(value) T.constant_signal('Temperature', 'temperature', value);
charge = T.step_signal('Voltage', 'demand', 5, 1e4, 0);
cases = {};
for value = [280 298 350]
  cases{end+1} = tank_case(T, sprintf('ramp_T%d', value), {}, {no_purge; one_m3; warm(value); ramp('Voltage', 'demand', 0, 2e4, 0)}, 1, 1000); %#ok<AGROW>
end
steps = sum_of_steps(T, 'demand', [1 3 5], [5e3 5e3 -9e3]);
cases{end+1} = tank_case(T, 'step', {}, [{no_purge; one_m3; warm(298)}; steps], 7, 1400);
cases{end+1} = tank_case(T, 'negative', {}, {no_purge; one_m3; warm(298); ramp('Voltage', 'demand', -2e4, 4e4, 0)}, 1, 1000);
cases{end+1} = tank_case(T, 'efficiency', {'eff_vec', '[0.5; 0.6; 0.75; 0.8; 0.9]'}, ...
    {no_purge; one_m3; ramp('Temperature', 'temperature', 250, 15, 0); T.constant_signal('Voltage', 'demand', 1e4)}, 10, 1000);
cases{end+1} = tank_case(T, 'ph_volume', {}, {no_purge; ramp('Volume', 'volume', 1, 0.2, 6); warm(298); charge}, 16, 1600);
cases{end+1} = tank_case(T, 'ph_temperature', {}, {no_purge; one_m3; ramp('Temperature', 'temperature', 260, 10, 6); charge}, 20, 2000);
cases{end+1} = tank_case(T, 'dyn_ph', dynamic, {no_purge; one_m3; warm(298); T.constant_signal('Voltage', 'demand', 5e3)}, 60, 3000);
cases{end+1} = tank_case(T, 'dyn_purge', [dynamic {'pH0', '7'}], ...
    [{one_m3; warm(298); T.constant_signal('Voltage', 'demand', 5e3)}; sum_of_steps(T, 'purge', [6 8 10 24], [1 -1 2 -2])], 40, 4000);
end

% 0에서 시작해 times_s마다 changes만큼 바뀌는 신호.
function blocks = sum_of_steps(T, node, times_s, changes)
count = numel(times_s);
blocks = {T.step_signal([node '1'], [node '_sum1'], times_s(1), 0, changes(1))};
for k = 2:count
  target = sprintf('%s_sum%d', node, k);
  if k == count, target = node; end
  blocks = [blocks; {T.step_signal(sprintf('%s%d', node, k), sprintf('%s_part%d', node, k), times_s(k), 0, changes(k))
      {sprintf('%sAdd%d', node, k), 'fl_lib/Physical Signals/Functions/PS Add', {}, ...
       {'L1', sprintf('%s_sum%d', node, k - 1), 'L2', sprintf('%s_part%d', node, k), 'R1', target}}}]; %#ok<AGROW>
end
end

function spec = tank_case(T, name, parameters, signals, stop_s, steps)
% 포트 순서: L = [purge, 물 부피, 온도, +, −], R = [purge 부피, pH, 수소, 물].
ports = {'L1', 'purge', 'L2', 'volume', 'L3', 'temperature', 'L4', 'p', 'L5', 'ground', 'R1', 'y1', 'R2', 'y2', 'R3', 'y3', 'R4', 'y4'};
blocks = [{{'Tank', 'ee_lib/Sources/Electrolyzer', parameters, ports}; T.voltage_source('Terminal', 'demand', 'p')}; signals];
columns = {'purge', 'purge', '1'; 'vol', 'volume_m3', 'm^3'; 'T', 'T_K', 'K'; 'v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'pH', 'pH', '1'
           'mdotH2', 'H2_kg_per_s', 'kg/s'; 'mdotH2O', 'H2O_kg_per_s', 'kg/s'; 'volPurging', 'purge_volume_m3', 'm^3'};
spec = struct('name', ['el_' name], 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'device', 'Tank', 'columns', {columns});
end

function data = record(T, spec, output_folder, factor)
model = T.model('k312p_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'RelTol', num2str(1e-9*factor, 17), 'AbsTol', num2str(1e-11*factor, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 300);
if numel(result.tout) ~= spec.steps + 1, error('%s: 제한 시간 안에 끝나지 않았다 (%d점).', spec.name, numel(result.tout)); end
device = result.simlog.(spec.device);
data = result.tout(:);
for k = 1:size(spec.columns, 1)
  series = device.(spec.columns{k, 1}).series;
  time_s = series.time;
  if ~isequal(time_s(:), result.tout(:)), error('%s: 기록 시각이 출력 시각과 다르다.', spec.name); end
  data = [data, series.values(spec.columns{k, 3})]; %#ok<AGROW>
end
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312p_' spec.name '.csv']), 'w');
fprintf(file, 't_s,%s\n', strjoin(spec.columns(:, 2)', ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
