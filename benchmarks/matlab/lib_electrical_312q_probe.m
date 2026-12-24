function records = lib_electrical_312q_probe(output_folder, selected, tolerance_factor)
% 작업 312q: DC-DC Converter와 Thyristor를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312q_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312q_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312q_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9, AbsTol 1e-11. Simscape 국소 풀이기는 쓰지 않는다. 모델은 simscape_record_tools.m으로 만든다.
% 열은 블록의 시뮬레이션 기록(simlog)에서 읽는다. 적지 않은 파라미터는 블록 기본값이다.
% 결과 설명: docs/problems/312q-pc-probe.md
%
% DC-DC Converter (i1, i2의 양수는 모두 + 단자로 들어가는 방향. 부하를 주면 i2는 음수다)
%   dc_load:          입력 24 V. 출력 저항 100 Ω → 1 Ω (1 s).
%   dc_input_down:    입력 30 V → 0 V (1 s), 출력 20 Ω.
%   dc_input_low:     입력 0 V → 0.85 V (1 s), 출력 20 Ω. (0.9 V를 지나 올리면 Simscape 초기화가 실패한다.)
%   dc_uni_backfeed:  단방향. 출력에 10 Ω을 거친 전압원 5 V → 15 V (1 s).
%   dc_bi_reverse:    양방향. 출력으로 2 A → 0.1 A를 밀어 넣는다 (1 s).
%   dc_bi_step:       양방향. 0.5 s에 부하 1 A → 역방향 1 A.
%   dc_bi_crossing:   양방향. 부하 1 A → 역방향 1 A 경사 (1 s). 0을 지난 뒤 블록이 이상한 해에 머문다.
%   dc_dynamics:      시정수 켬, 처음 요구 전압 4 V. 0.3 s에 부하 0.2 A → 1.2 A.
%   dc_external:      외부 기준, 시정수 켬. 0.3 s에 8 V → 12 V, 0.45 s에 부하 0.2 A → 1.2 A.
%   dc_droop_percent: 백분율 드룹. 부하 3 A → 0 A (1 s).
%   dc_droop_percent_external: 외부 기준 12 V, 백분율 드룹의 기준 전압 8 V. 부하는 같다.
%   dc_table1:        효율 표 (전류), 단방향. 부하 3 A → 0 A.
%   dc_table2_V<10|24|36|60>: 효율 표 (전류, 입력 전압), 양방향, 입력 10, 24, 36, 60 V. 부하 3 A → 0.05 A.
%   dc_table2_reverse: 같은 표, 입력 24 V. 역방향 3 A → 0.05 A.
%   dc_heat:          열 포트 있음. H에서 0.5 W/K로 300 K 외기에 식힌다. 50 s에 부하 0.5 A → 2 A. 400 s.
%   dc_table_T<270|290|310>: 효율 표 (전류, 온도), H 온도 고정. 부하 3 A → 0 A.
%   dc_table_VT290:   효율 표 (전류, 입력 전압, 온도), 24 V, 290 K.
%
% Thyristor (th_eq_*는 기본 방식, th_tab_*는 표 방식)
%   *_block:      게이트 전류 0. 양극 전압은 500 V, 1 Hz 사인 (1 s).
%   *_gate:       원천을 10 ms 동안 12 V까지 올린다. 120 Ω. 0.1 s부터 게이트 전류를 20 µA/s로 올린다.
%   *_turn_off:   게이트 10 mA를 0.1 s까지만 준다. 원천 12 V → −2 V (1 s), 120 Ω.
%   *_phase:      120 V (진폭 169.7 V), 60 Hz, 120 Ω, R_GK 1 kΩ. 게이트 10 mA 펄스를 반 주기의 90°부터 1 ms 동안. 두 주기.
%   *_on_curve:   게이트 10 mA. 원천 0 → 600 V, 100 Ω (1 s). 표 방식은 소자 양 끝에 1 nF를 단다 (없으면 표의 꺾인 점에서 풀이가 멈춘다). 이 사례만 허용 오차가 10배다.
%   th_eq_turn_on: 원천을 20 µs 동안 12 V까지 올린다. 120 Ω. 30 µs에 게이트 10 mA.
%   th_eq_dvdt<50|100>: R_GK 1 kΩ, 400 Ω. 원천을 1 µs부터 50, 100 V/µs로 400 V까지.
%   th_tab_dvdt100: 표 방식으로 같은 회로.
%   th_tab_delay<05|10|100>: 지연 5 µs (1 mA), 상승 10 µs. 12 V, 120 Ω. 2 µs에 게이트 0.5, 1, 10 mA.
%   th_tab_short_pulse: 같은 설정, R_GK 1 kΩ. 1 mA를 9 µs 동안만 준다. 켜지다가 만다.
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [converter_cases(T), thyristor_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
end

function block = ramp(name, node, initial, slope, start_s)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', ...
         {'slope', num2str(slope, 17), 'initial_output', num2str(initial, 17), 'start_time', num2str(start_s, 17)}, {'R1', node}};
end

function block = temperature_source(name, node, value)
block = {name, 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature', num2str(value, 17)}, {'L1', node}};
end

% 신호만큼 전류를 절점으로 밀어 넣는 원천 (음수면 빼낸다).
function block = inject_current(name, node, signal)
block = {name, 'fl_lib/Electrical/Electrical Sources/Controlled Current Source', {}, {'L1', node, 'R1', signal, 'R2', 'ground'}};
end

function cases = converter_cases(T)
bidirectional = {'reversible', 'ee.enum.converters.directionality.bidirectional'};
dynamic = {'model_dynamics', 'ee.enum.converters.dynamics.yes', 'v_ini', '4'};
external = {'Vref_option', 'ee.enum.converters.voltageref.external'};
percent = {'droop_param', 'ee.enum.converters.droop.percent'};
table = {'losses_option', 'ee.enum.converters.lossesOption.tabulated'};
values = '[60 64 70; 70 75 82; 78 80 88; 71 74 79]';
by_voltage = [table {'tableOption', 'ee.enum.converters.lossTableOption.currentVoltage', 'eff_2D_table', values}];
thermal = {'SourceFile', 'ee.semiconductors.converters.dc_dc_converter_thermal'};
by_temperature = [thermal table {'eff_2D_table', values}];
by_both = [thermal table {'tableOption', 'ee.enum.converters.lossTableOptionThermal.currentVoltageTemp', ...
           'eff_3D_table', ['cat(3, ' values ', ' values ' - 10, ' values ' - 30)']}];
input = @(volt) T.dc_voltage('Input', 'a', volt);
load = inject_current('Load', 'p', 's');
load_to_zero = {load; ramp('Demand', 's', -3, 3, 0)};
resistor = T.resistor('Load', 'p', 'ground', 20);
convection = {'Convection', 'fl_lib/Thermal/Thermal Elements/Convective Heat Transfer', {'area', '1', 'heat_tr_coeff', '0.5'}, {'L1', 'h', 'R1', 'ambient'}};
variable = {'Load', 'fl_lib/Electrical/Electrical Elements/Variable Resistor', {}, {'L1', 's', 'L2', 'p', 'R1', 'ground'}};
cases = {
  converter('load', {}, {input(24); variable; ramp('Demand', 's', 100, -99, 0)}, 1, 1000)
  converter('input_down', {}, {ramp('Demand', 's', 30, -30, 0); T.voltage_source('Input', 's', 'a'); resistor}, 1, 1000)
  converter('input_low', {}, {ramp('Demand', 's', 0, 0.85, 0); T.voltage_source('Input', 's', 'a'); resistor}, 1, 500)
  converter('uni_backfeed', {}, {input(24); ramp('Demand', 's', 5, 10, 0); T.voltage_source('Source', 's', 'q'); T.resistor('Load', 'q', 'p', 10)}, 1, 500)
  converter('bi_reverse', bidirectional, {input(24); load; ramp('Demand', 's', 2, -1.9, 0)}, 1, 500)
  converter('bi_step', bidirectional, {input(24); load; T.step_signal('Demand', 's', 0.5, -1, 1)}, 1, 500)
  converter('bi_crossing', bidirectional, {input(24); load; ramp('Demand', 's', -1, 2, 0)}, 1, 500)
  converter('dynamics', dynamic, {input(24); load; T.step_signal('Demand', 's', 0.3, -0.2, -1.2)}, 0.6, 1200)
  converter('external', [dynamic external], {input(24); load; T.step_signal('Demand', 's', 0.45, -0.2, -1.2); T.step_signal('Reference', 'x', 0.3, 8, 12)}, 0.6, 1200)
  converter('droop_percent', percent, [{input(24)}; load_to_zero], 1, 300)
  converter('droop_percent_external', [percent external {'Vref_droop', '8'}], [{input(24); T.constant_signal('Reference', 'x', 12)}; load_to_zero], 1, 300)
  converter('table1', table, [{input(24)}; load_to_zero], 1, 600)}';
for volt = [10 24 36 60]
  cases{end+1} = converter(sprintf('table2_V%d', volt), [by_voltage bidirectional], {input(volt); load; ramp('Demand', 's', -3, 2.95, 0)}, 1, 590); %#ok<AGROW>
end
cases{end+1} = converter('table2_reverse', [by_voltage bidirectional], {input(24); load; ramp('Demand', 's', 3, -2.95, 0)}, 1, 590);
cases{end+1} = converter('heat', thermal, {input(24); load; T.step_signal('Demand', 's', 50, -0.5, -2); convection; temperature_source('Heat', 'ambient', 300)}, 400, 2000);
for kelvin = [270 290 310]
  cases{end+1} = converter(sprintf('table_T%d', kelvin), by_temperature, [{input(24); temperature_source('Heat', 'h', kelvin)}; load_to_zero], 1, 600); %#ok<AGROW>
end
cases{end+1} = converter('table_VT290', by_both, [{input(24); temperature_source('Heat', 'h', 290)}; load_to_zero], 1, 600);
end

function spec = converter(name, parameters, others, stop_s, steps)
% 포트 순서: L = [1+, 1−, (Vref)], R = [2+, 2−, (H)].
ports = {'L1', 'a', 'L2', 'ground', 'R1', 'p', 'R2', 'ground'};
if any(strcmp(parameters, 'ee.enum.converters.voltageref.external')), ports = [ports {'L3', 'x'}]; end
thermal = any(strcmp(parameters, 'SourceFile'));
if thermal, ports = [ports {'R3', 'h'}]; end
blocks = [{{'Converter', 'ee_lib/Semiconductors & Converters/Converters/DC-DC~Converter', parameters, ports}}; others(:)];
columns = {'v1', 'v1_V', 'V'; 'i1', 'i1_A', 'A'; 'v2', 'v2_V', 'V'; 'i2', 'i2_A', 'A'; 'powerDissipated', 'loss_W', 'W'};
if thermal, columns = [columns; {'T', 'T_K', 'K'; 'Q', 'heat_in_W', 'W'}]; end
spec = struct('name', ['dc_' name], 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'device', {{'Converter'}}, 'columns', {columns});
end

function cases = thyristor_cases(T)
tabulated = {'model_type', 'ee.enum.semiconductors.thyristorModelType.tabulated'};
delayed = [tabulated {'t_on_delay', '5e-6', 't_on_rise', '10e-6'}];
gate = inject_current('Gate', 'g', 'sg');
gate_off = T.constant_signal('GateSignal', 'sg', 0);
gate_on = T.constant_signal('GateSignal', 'sg', 0.01);
shunt = T.resistor('Shunt', 'g', 'ground', 1000);
supply = {T.dc_voltage('Supply', 'b', 12); T.resistor('Load', 'b', 'a', 120)};
% 원천 신호: 0에서 rise_s 동안 volt까지 직선으로 올린다. 처음부터 전압을 주면 기본 방식은 접합 용량 때문에 0 s에 켜진다.
raised = @(volt, rise_s) {ramp('Rise', 'r', 0, volt/rise_s, 0)
                          {'Limit', 'fl_lib/Physical Signals/Nonlinear Operators/PS Saturation', {'upper_limit', num2str(volt), 'lower_limit', '0'}, {'L1', 'r', 'R1', 's'}}};
driven = @(ohm) {T.voltage_source('Supply', 's', 'b'); T.resistor('Load', 'b', 'a', ohm)};
limited = @(slope) {ramp('Rise', 'r', 0, slope, 1e-6)
                    {'Limit', 'fl_lib/Physical Signals/Nonlinear Operators/PS Saturation', {'upper_limit', '400', 'lower_limit', '0'}, {'L1', 'r', 'R1', 's'}}};
cycle = 1/60;
cases = {};
for mode = {'eq', 'tab'}
  tab = strcmp(mode{1}, 'tab');
  parameters = {}; helper = {};
  if tab, parameters = tabulated; helper = {T.capacitor('Helper', 'a', 'ground', 1e-9, 0)}; end
  make = @(name, parameters, others, stop_s, steps) thyristor([mode{1} '_' name], parameters, others, stop_s, steps, tab);
  cases = [cases, {
    make('block', parameters, {gate; gate_off; T.voltage_source('Supply', 's', 'a'); T.sine_signal('Anode', 's', 500, 0, 1, 0)}, 1, 1000)
    make('gate', parameters, [{gate; ramp('GateSignal', 'sg', 0, 2e-5, 0.1)}; raised(12, 1e-2); driven(120)], 1.1, 1100)
    make('turn_off', parameters, [{gate; T.step_signal('GateSignal', 'sg', 0.1, 0.01, 0); ramp('Anode', 's', 12, -14, 0)}; driven(120)], 1, 2000)
    make('phase', parameters, [{gate; shunt; T.sine_signal('Anode', 's', 120*sqrt(2), 0, 60, 0)}; driven(120); ...
         pulse_train(T, 'sg', (0.25 + [0 0.5 1 1.5])*cycle, 1e-3, 0.01)], 2*cycle, 4000)
    make('on_curve', parameters, [{gate; gate_on; ramp('Anode', 's', 0, 600, 0)}; driven(100); helper], 1, 1000)}']; %#ok<AGROW>
end
cases{end+1} = thyristor('eq_turn_on', {}, [{gate; T.step_signal('GateSignal', 'sg', 30e-6, 0, 0.01)}; raised(12, 20e-6); driven(120)], 50e-6, 5000, false);
for slope = [50 100]
  cases{end+1} = thyristor(sprintf('eq_dvdt%d', slope), {}, [{shunt}; limited(slope*1e6); driven(400)], 20e-6, 2000, false); %#ok<AGROW>
end
cases{end+1} = thyristor('tab_dvdt100', tabulated, [{shunt}; limited(100e6); driven(400)], 20e-6, 2000, true);
for milliampere = [0.5 1 10]
  cases{end+1} = thyristor(sprintf('tab_delay%02d', round(10*milliampere)), delayed, ...
      [{gate; T.step_signal('GateSignal', 'sg', 2e-6, 0, milliampere*1e-3)}; supply], 60e-6, 3000, true); %#ok<AGROW>
end
cases{end+1} = thyristor('tab_short_pulse', delayed, [{gate; shunt}; pulse_train(T, 'sg', 2e-6, 9e-6, 1e-3); supply], 60e-6, 3000, true);
end

% starts_s마다 width_s 동안 height가 되는 신호.
function blocks = pulse_train(T, node, starts_s, width_s, height)
times_s = reshape([starts_s; starts_s + width_s], 1, []);
signs = repmat([1 -1], 1, numel(starts_s));
count = numel(times_s);
blocks = {T.step_signal([node '1'], [node '_sum1'], times_s(1), 0, height)};
for k = 2:count
  target = sprintf('%s_sum%d', node, k);
  if k == count, target = node; end
  blocks = [blocks; {T.step_signal(sprintf('%s%d', node, k), sprintf('%s_part%d', node, k), times_s(k), 0, signs(k)*height)
      {sprintf('%sAdd%d', node, k), 'fl_lib/Physical Signals/Functions/PS Add', {}, ...
       {'L1', sprintf('%s_sum%d', node, k - 1), 'L2', sprintf('%s_part%d', node, k), 'R1', target}}}]; %#ok<AGROW>
end
end

function spec = thyristor(name, parameters, others, stop_s, steps, tab)
% 포트 순서: L = 게이트, R = [양극, 음극].
blocks = [{{'Device', 'ee_lib/Semiconductors & Converters/Thyristor', parameters, {'L1', 'g', 'R1', 'a', 'R2', 'ground'}}}; others(:)];
columns = {'vak', 'v_AK_V', 'V'; 'ia', 'i_A_A', 'A'; 'vgk', 'v_GK_V', 'V'; 'ig', 'i_G_A', 'A'};
if tab, columns = [columns; {'thyristor1.thyristor_state', 'on_fraction', '1'}]; end
spec = struct('name', ['th_' name], 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'device', {{'Device'}}, 'columns', {columns});
end

function data = record(T, spec, output_folder, factor)
% 이 사례는 더 좁은 허용 오차에서 표의 꺾인 점을 지나지 못한다.
if strcmp(spec.name, 'th_tab_on_curve'), factor = 10*factor; end
model = T.model('k312q_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'RelTol', num2str(1e-9*factor, 17), 'AbsTol', num2str(1e-11*factor, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 300);
if numel(result.tout) ~= spec.steps + 1, error('%s: 제한 시간 안에 끝나지 않았다 (%d점).', spec.name, numel(result.tout)); end
data = result.tout(:);
for k = 1:size(spec.columns, 1)
  node = result.simlog.(spec.device{1});
  for part = strsplit(spec.columns{k, 1}, '.'), node = node.(part{1}); end
  time_s = node.series.time;
  if ~isequal(time_s(:), result.tout(:)), error('%s: 기록 시각이 출력 시각과 다르다.', spec.name); end
  data = [data, node.series.values(spec.columns{k, 3})]; %#ok<AGROW>
end
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312q_' spec.name '.csv']), 'w');
fprintf(file, 't_s,%s\n', strjoin(spec.columns(:, 2)', ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
