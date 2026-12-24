function records = lib_electrical_312t_probe(output_folder, selected, tolerance_factor)
%LIB_ELECTRICAL_312T_PROBE 작업 312t: Modular Multilevel Converter (Arm, Leg, 3상)와 RC Servo를 밖에서 측정한다.
%
%   lib_electrical_312t_probe('../data')                 % 모든 사례
%   lib_electrical_312t_probe('../data', {'mm_half'})    % 고른 사례만
%   lib_electrical_312t_probe(folder, {}, 10)            % 허용 오차를 10배로
%
% 블록 원본은 열지 않는다. 파라미터 창, 단자 값, 공개된 simlog만 쓴다.
% 출력: simscape_lib_electrical_312t_<사례>.csv. 첫 열은 시간 t_s다. 식과 결론: docs/problems/312t-pc-probe.md
% 따로 적지 않은 값은 블록 기본값이다. 전류의 +는 팔의 + 단자로 들어가는 쪽이다. 게이트 켜짐은 상세 모델 10 V, 등가 모델 1이다.
%
% mm_ 팔, 회로: 직류 -> R 1 Ohm -> L 1 mH -> 팔 -> 접지, C = 1 mF (Nuri fixture와 같은 회로)
%   mm_half, mm_full          하프 900 V, 모듈 2개 (처음 400, 450 V) / 풀 300 V, 모듈 1개 (500 V)
%   mm_half_blocked           하프, 1 ms 뒤 게이트를 모두 끈다
%   mm_half_pwm, mm_full_pwm, mm_blocked_pwm   같은 회로, PWM 등가 모델 (하프의 처음 전압은 425 V, 처음 전류는 1 A)
% mm_ 팔, 전류원 ±10 A, C = 1 F, ESR 0.5 Ohm, 스위치 Ron 0.02 Ohm, 다이오드 Ron 0.05 Ohm (끝 글자 p는 +10 A, m은 -10 A)
%   mm_gates_half_p/m, mm_gates_full_p/m       게이트 조합을 1 ms마다 바꾼다 (상세)
%   mm_pwm_half_p/m, mm_pwm_full_p/m           같은 조합과 소수 게이트 (PWM 등가)
%   mm_wave_half_p/m, mm_wave_full_p/m         ref를 -1.5 -> 1.5로 올린다 (파형 등가, 모듈 2개)
%   mm_wave_zero                               ref를 -0.002 -> 0.002로 올린다 (막힘 폭)
% mm_ 다리와 3상, C = 2 mF, 팔 인덕터 5 mH, 0.5 Ohm
%   mm_leg                    상세, ±500 V, 부하 10 Ohm, 모듈 2개 (260, 250, 240, 230 V)
%   mm_leg_wave, mm_leg_pwm   같은 회로, 처음 250 V, ref = [0.4, -0.4] / 게이트 [0.7 0.3]×2, [0.3 0.7]×2
%   mm_three                  상세 3상, ±50 V, 모듈 1개 (100 ... 150 V), 게이트를 한 팔씩 켠다
%   mm_three_wave             파형 등가 3상, ref = [0.4 -0.4 0.1 -0.1 -0.5 0.5]
% rc_ : RC Servo. 펄스 5 V, 20 ms마다. 처음 각도 90도, 펄스 폭 초깃값 1.5 ms. 축은 따로 적지 않으면 비어 있다
%   rc_step, rc_resolution, rc_error   요구 100도 / 분해능 2도 / 측정 오류 3도
%   rc_inertia                축에 1e-4 kg m^2, 요구 100도 (멈추지 않고 떨린다)
%   rc_supply6, rc_supply1    요구 120도, 전원 6 V, 1 V
%   rc_parameters             스톨 토크 5, 백드라이브 0.2 kgf cm, 60도 0.2 s, 감속비 100
%   rc_load                   요구 180도, 미는 토크 0.12 N m
%   rc_push                   요구 96도, 미는 토크 0 -> 0.4 N m, 축에 1e-4 kg m^2
%   rc_unpowered, rc_open     전원 0 V / 전원 끊김 (1 MOhm), 미는 토크 0 -> 0.4 / 0 -> 0.1 N m, 축에 1e-3 kg m^2
%   rc_long, rc_short         펄스 폭 범위 1000~2000 us, 펄스 2.4 ms / 0.5 ms (범위 밖)
%   rc_endstop                끝 멈춤 60~100도, 요구 180도
%   rc_weak_pulse, rc_lost    펄스 2.9 V (임계값 아래) / 펄스 두 개 뒤 끊김
%   rc_brownout               전원이 0.05~0.15 s에 0 V
%   rc_inside                 처음 각도 95.92도 (오차 0.147도, 분해능과 그 2배 사이)
if nargin < 1, output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [converter_cases(T), servo_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  try
    records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
  catch problem
    fprintf('!! %s: %s\n', spec.name, problem.message);
  end
end
end

function spec = make_spec(name, blocks, stop_s, steps, columns, tolerance)
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'columns', {columns}, 'tolerance', tolerance);
end

function text = vector(values)
text = ['[' strjoin(arrayfun(@(x) num2str(x, 17), values(:)', 'UniformOutput', false), ' ') ']'];
end

function blocks = vector_steps(node, time_s, values)
% 구간마다 일정한 벡터 신호. values의 행은 구간, 열은 원소다. time_s(1) = 0
count = size(values, 1);
first = node;
if count > 1, first = [node 'a1']; end
blocks = {{'Gate1', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', vector(values(1, :))}, {'R1', first}}};
for k = 2:count
  target = sprintf('%sa%d', node, k);
  if k == count, target = node; end
  blocks = [blocks
            {{sprintf('Gate%d', k), 'fl_lib/Physical Signals/Sources/PS Step', {'step_time', num2str(time_s(k), 17), 'initial_value', vector(0*values(k, :)), 'final_value', vector(values(k, :) - values(k-1, :))}, {'R1', sprintf('%sb%d', node, k)}}
             {sprintf('GateSum%d', k), 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', sprintf('%sa%d', node, k-1), 'L2', sprintf('%sb%d', node, k), 'R1', target}}}]; %#ok<AGROW>
end
end

function blocks = piecewise(name, node, time_s, value)
slope = [diff(value)./diff(time_s), 0];
change = [slope(1), diff(slope)];
blocks = {{[name 'Start'], 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', num2str(value(1), 17)}, {'R1', [node 'a0']}}};
for k = 1:numel(time_s)
  target = sprintf('%sa%d', node, k);
  if k == numel(time_s), target = node; end
  blocks = [blocks
            {{sprintf('%sRamp%d', name, k), 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str(change(k), 17), 'start_time', num2str(time_s(k), 17)}, {'R1', sprintf('%sp%d', node, k)}}
             {sprintf('%sAdd%d', name, k), 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', sprintf('%sa%d', node, k-1), 'L2', sprintf('%sp%d', node, k), 'R1', target}}}]; %#ok<AGROW>
end
end

% ---------- Modular Multilevel Converter ----------
function cases = converter_cases(T)
folder = 'ee_lib/Semiconductors &~Converters/Converters/Modular Multilevel~Converter';
arm = @(parameters) {{'Device', [folder ' Arm'], parameters, {'L1', 'gate', 'L2', 'p', 'L3', 'ground', 'R1', 'vcout'}}};
leg = @(parameters) {{'Device', [folder ' Leg'], parameters, {'L1', 'gate', 'L2', 'plus', 'L3', 'minus', 'R1', 'a', 'R2', 'vcout'}}};
three = @(parameters) {{'Device', [folder '~(Three-Phase)'], [{'port_option', 'ee.enum.threePhasePort.expanded'} parameters], ...
    {'L1', 'gate', 'L2', 'plus', 'L3', 'minus', 'R1', 'a', 'R2', 'b', 'R3', 'c', 'R4', 'vcout'}}};
full = {'topology_option', 'ee.enum.converters.mmctopology.fullbridge'};
pwm = {'fidelity_option', 'ee.enum.converters.mmcfidelity.equivalent_pwm'};
wave = {'fidelity_option', 'ee.enum.converters.mmcfidelity.equivalent_waveform'};
arm_columns = {'p.v', 'v_arm_V', 'V'; 'vc_out', 'vc_V', 'V'};
gate_column = {'G', 'gate_', ''};
ref_column = {'ref', 'ref', ''};
circuit = @(name, parameters, source, time_s, gates, stop_s, start_A) make_spec(name, [arm(parameters); {T.dc_voltage('Source', 's', source); T.resistor('SeriesR', 's', 'm', 1); T.inductor('SeriesL', 'm', 'p', 1e-3, start_A)}
    vector_steps('gate', time_s, gates)], stop_s, 2000, [{'SeriesL.i_L', 'i_arm_A', 'A'}; arm_columns], 1e-7);
two = {'Nsm', '2', 'Csm', '1e-3', 'vc_init', '[400 450]'};
two_equal = {'Nsm', '2', 'Csm', '1e-3', 'vc_init', '425'};
one = [full {'Csm', '1e-3', 'vc_init', '500'}];
half_time = [0 1e-3 2e-3 3e-3]; half_gates = [1 0 0 1; 1 0 1 0; 0 1 1 0; 0 1 0 1];
full_time = [0 1e-3 2e-3]; full_gates = [1 0 0 1; 0 1 1 0; 1 0 1 0];
blocked_gates = [1 0 0 1; 0 0 0 0];
big = {'Csm', '1', 'Rsm', '0.5', 'vc_init', '500', 'Ron', '0.02', 'diode_Ron', '0.05'};
source_of = @(ampere) {{'Drive', 'fl_lib/Electrical/Electrical Sources/DC Current Source', {'i0', num2str(-ampere)}, {'L1', 'ground', 'R1', 'p'}}};
static = @(name, parameters, ampere, gates) make_spec(name, [arm([big parameters]); source_of(ampere); vector_steps('gate', (0:size(gates, 1)-1)*1e-3, gates)], ...
    size(gates, 1)*1e-3, size(gates, 1)*10, [gate_column; arm_columns], 1e-7);
sweep = @(name, parameters, ampere, limit) make_spec(name, [arm([big wave parameters]); source_of(ampere)
    {{'Reference', 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str(2*limit), 'initial_output', num2str(-limit)}, {'R1', 'gate'}}}], 1, 600, [ref_column; arm_columns], 1e-7);
combos = dec2bin(0:15) - '0';
combos = combos(~(combos(:, 1) & combos(:, 2)) & ~(combos(:, 3) & combos(:, 4)), :);
leg_columns = {'a.v', 'v_a_V', 'V'; 'iLp', 'i_upper_A', 'A'; 'iLn', 'i_lower_A', 'A'; 'vc_out', 'vc_V', 'V'};
three_columns = {'a.v', 'v_a_V', 'V'; 'b.v', 'v_b_V', 'V'; 'c.v', 'v_c_V', 'V'; 'iLpa', 'i_upper_a_A', 'A'; 'iLna', 'i_lower_a_A', 'A'; 'iLpb', 'i_upper_b_A', 'A'; 'iLnb', 'i_lower_b_A', 'A'
                 'iLpc', 'i_upper_c_A', 'A'; 'iLnc', 'i_lower_c_A', 'A'; 'vc_out', 'vc_V', 'V'};
rails = @(volt) {T.dc_voltage('Upper', 'plus', volt); T.dc_voltage('Lower', 'minus', -volt)};
branch = {'Csm', '2e-3', 'La', '5e-3', 'Ra', '0.5'};
load_a = {T.resistor('LoadA', 'a', 'ground', 10)};
load_abc = [load_a; {T.resistor('LoadB', 'b', 'ground', 10); T.resistor('LoadC', 'c', 'ground', 10)}];
one_by_one = zeros(6, 12);
for k = 1:6, one_by_one(k, 2:2:12) = 10; one_by_one(k, 2*k-1:2*k) = [10 0]; end
cases = {
  circuit('mm_half', two, 900, half_time, 10*half_gates, 4e-3, 0)
  circuit('mm_full', one, 300, full_time, 10*full_gates, 3e-3, 0)
  circuit('mm_half_blocked', two, 900, [0 1e-3], 10*blocked_gates, 4e-3, 0)
  circuit('mm_half_pwm', [pwm two_equal], 900, half_time, half_gates, 4e-3, 1)
  circuit('mm_full_pwm', [pwm one], 300, full_time, full_gates, 3e-3, 0)
  circuit('mm_blocked_pwm', [pwm two_equal], 900, [0 1e-3], blocked_gates, 4e-3, 1)
  static('mm_gates_half_p', {}, 10, 10*[0 0; 1 0; 0 1])
  static('mm_gates_half_m', {}, -10, 10*[0 0; 1 0; 0 1])
  static('mm_gates_full_p', full, 10, 10*combos)
  static('mm_gates_full_m', full, -10, 10*combos)
  static('mm_pwm_half_p', pwm, 10, [0 0; 1 0; 0 1; 1 1; .5 .5; .5 0; .3 .2; 2 0; -.5 0])
  static('mm_pwm_half_m', pwm, -10, [0 0; 1 0; 0 1; 1 1; .5 .5; .5 0; .3 .2; 2 0; -.5 0])
  static('mm_pwm_full_p', [pwm full], 10, [combos; .7 .3 .2 .8; .5 0 0 0; 0 0 .5 0])
  static('mm_pwm_full_m', [pwm full], -10, [combos; .7 .3 .2 .8; .5 0 0 0; 0 0 .5 0])
  sweep('mm_wave_half_p', {'Nsm', '2'}, 10, 1.5)
  sweep('mm_wave_half_m', {'Nsm', '2'}, -10, 1.5)
  sweep('mm_wave_full_p', [full {'Nsm', '2'}], 10, 1.5)
  sweep('mm_wave_full_m', [full {'Nsm', '2'}], -10, 1.5)
  sweep('mm_wave_zero', {'Nsm', '2'}, 10, 0.002)
  make_spec('mm_leg', [leg([branch {'Nsm', '2', 'vc_init', '[260 250 240 230]'}]); rails(500); load_a; vector_steps('gate', half_time, 10*[1 0 0 1 0 1 0 1; 0 1 1 0 0 1 0 1; 0 1 0 1 1 0 0 1; 0 1 0 1 0 1 1 0])], 4e-3, 2000, leg_columns, 1e-7)
  make_spec('mm_leg_wave', [leg([branch wave {'Nsm', '2', 'vc_init', '250'}]); rails(500); load_a; vector_steps('gate', 0, [.4 -.4])], 20e-3, 2000, leg_columns, 1e-7)
  make_spec('mm_leg_pwm', [leg([branch pwm {'Nsm', '2', 'vc_init', '250'}]); rails(500); load_a; vector_steps('gate', 0, [.7 .3 .7 .3 .3 .7 .3 .7])], 20e-3, 2000, leg_columns, 1e-7)
  make_spec('mm_three', [three([branch {'vc_init', '[100 110 120 130 140 150]'}]); rails(50); load_abc; vector_steps('gate', (0:5)*1e-3, one_by_one)], 6e-3, 3000, three_columns, 1e-7)
  make_spec('mm_three_wave', [three([branch wave {'vc_init', '500'}]); rails(500); load_abc; vector_steps('gate', 0, [.4 -.4 .1 -.1 -.5 .5])], 20e-3, 2000, three_columns, 1e-7)}';
end

% ---------- RC Servo ----------
function cases = servo_cases(T)
source = 'ee_lib/Electromechanical/Brushed Motors/RC Servo';
columns = {'s.v', 'signal_V', 'V'; 'p.v', 'supply_V', 'V'; 'i', 'supply_A', 'A'; 'i_s', 'signal_A', 'A'; 'angle', 'angle_deg', 'deg'; 'angle_demand', 'demand_deg', 'deg'; 'pulse_width', 'pulse_width_ms', 'ms'
           'w', 'speed_rad_per_s', 'rad/s'; 'motor_torque', 'motor_torque_Nm', 'N*m'; 'torque', 'output_torque_Nm', 'N*m'; 'Friction.t', 'friction_Nm', 'N*m'};
device = @(parameters) {{'Device', source, parameters, {'L1', 'signal', 'L2', 'vp', 'L3', 'ground', 'R1', 'shaft', 'R2', 'case'}}
                        {'Case', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'case'}}};
train = @(volt, width_s) {{'Pulse', 'ee_lib/Sources/Pulse Voltage Source', {'V1', '0', 'V2', num2str(volt), 'TD', '1e-3', 'TR', '1e-6', 'TF', '1e-6', 'PW', num2str(width_s, 12), 'PER', '20e-3'}, {'L1', 'signal', 'R1', 'ground'}}};
demand = @(degree) train(5, (550 + degree/180*1780)*1e-6 - 0.8e-6);   % 0.8 us: 임계값 3 V에서 잰 폭과 PW의 차이
battery = @(volt) {T.dc_voltage('Battery', 'vp', volt)};
inertia = @(value) {{'Load', 'fl_lib/Mechanical/Rotational Elements/Inertia', {'inertia', num2str(value)}, {'L1', 'shaft'}}};
push = @(time_s, torque) [piecewise('Push', 'push', time_s, torque); {{'PushSource', 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', {}, {'L1', 'case', 'R1', 'push', 'R2', 'shaft'}}}];
lost = [piecewise('Signal', 'level', [0 .001 .001001 .003 .003001 .021 .021001 .0225 .022501 .1], [0 0 5 5 0 0 5 5 0 0]); {T.voltage_source('SignalSource', 'level', 'signal')}];
brownout = [piecewise('Supply', 'supply', [0 .05 .051 .15 .151], [4.8 4.8 0 0 4.8]); {T.voltage_source('SupplySource', 'supply', 'vp')}];
servo = @(name, parameters, signal, supply, load, stop_s, steps) make_spec(name, [device(parameters); signal; supply; load], stop_s, steps, columns, 1e-7);
cases = {
  servo('rc_step', {}, demand(100), battery(4.8), {}, .1, 2000)
  servo('rc_resolution', {'resolution', '2'}, demand(100), battery(4.8), {}, .1, 2000)
  servo('rc_error', {'angle_meas_error', '3'}, demand(100), battery(4.8), {}, .1, 2000)
  servo('rc_inertia', {}, demand(100), battery(4.8), inertia(1e-4), .15, 6000)
  servo('rc_supply6', {}, demand(120), battery(6), {}, .15, 1500)
  servo('rc_supply1', {}, demand(120), battery(1), {}, .3, 1500)
  servo('rc_parameters', {'stall_torque', '5', 'time_60', '.2', 'backdrive_torque', '.2', 'ratio', '100'}, demand(120), battery(4.8), {}, .15, 1500)
  servo('rc_load', {}, demand(180), battery(4.8), push([0 .02 .025], [0 0 -.12]), .5, 5000)
  servo('rc_push', {}, demand(96), battery(4.8), [inertia(1e-4); push([0 .1 .4], [0 0 .4])], .4, 8000)
  servo('rc_unpowered', {}, demand(96), battery(0), [inertia(1e-3); push([0 .1 .4], [0 0 .4])], .4, 2000)
  servo('rc_open', {}, demand(96), {T.resistor('Open', 'vp', 'ground', 1e6)}, [inertia(1e-3); push([0 .1 .4], [0 0 .1])], .4, 2000)
  servo('rc_long', {'pulse_width_range', '[1000 2000]'}, train(5, 2.4e-3), battery(4.8), {}, .5, 2000)
  servo('rc_short', {'pulse_width_range', '[1000 2000]'}, train(5, .5e-3), battery(4.8), {}, .5, 2000)
  servo('rc_endstop', {'endstop_angles', '[60 100]'}, demand(180), battery(4.8), {}, .1, 2000)
  servo('rc_weak_pulse', {}, train(2.9, 2e-3), battery(4.8), {}, .1, 1000)
  servo('rc_lost', {}, lost, battery(4.8), {}, .2, 2000)
  servo('rc_brownout', {}, demand(180), brownout, {}, .3, 3000)
  servo('rc_inside', {'angle', '95.92', 'angle_specify', 'on', 'angle_priority', 'High'}, demand(96.0674), battery(4.8), {}, .05, 1000)}';
end

% ---------- 실행과 저장 ----------
function data = record(T, spec, output_folder, factor)
model = T.model('k312t_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
tolerance = spec.tolerance*factor;
set_param(model, 'RelTol', num2str(tolerance, 17), 'AbsTol', num2str(tolerance/100, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 60);
if numel(result.tout) ~= spec.steps + 1, error('제한 시간 안에 끝나지 않았다 (%d점).', numel(result.tout)); end
data = result.tout(:);
names = {'t_s'};
for k = 1:size(spec.columns, 1)
  parts = strsplit(spec.columns{k, 1}, '.');
  node = result.simlog;
  if ~strcmp(parts{1}, 'SeriesL'), node = node.Device; end
  for part = parts, node = node.(part{1}); end
  if isempty(spec.columns{k, 3}), values = node.series.values; else, values = node.series.values(spec.columns{k, 3}); end
  if size(values, 1) ~= numel(result.tout), error('%s: 기록 점의 수가 출력과 다르다.', spec.columns{k, 1}); end
  data = [data, values]; %#ok<AGROW>
  label = spec.columns{k, 2};
  if size(values, 2) == 1 && ~endsWith(label, '_'), names = [names, label]; continue; end %#ok<AGROW>
  for m = 1:size(values, 2), names = [names, regexprep(label, '^(vc|gate|ref)_?', sprintf('$1%d_', m))]; end %#ok<AGROW>
end
names = regexprep(names, '_$', '');
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312t_' spec.name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('== %s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
