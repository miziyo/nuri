function lib_electrical_311x_probe(output_folder, selected)
% 작업 311x: 3상 변압기 포화, H-Bridge, Average-Value Voltage Source Converter를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_311x_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_311x_probe(output_folder, selected) -> 고른 묶음만 쓴다 ({'transformer', 'h_bridge', 'converter'})
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {'transformer', 'h_bridge', 'converter'}; end
warning('off', 'all');
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
if any(strcmp(selected, 'transformer')), transformer_cases(output_folder); end
if any(strcmp(selected, 'h_bridge')), h_bridge_cases(output_folder); end
if any(strcmp(selected, 'converter')), converter_cases(output_folder); end
end

% ---------------------------------------------------------------------------------------------------------------
% 3상 변압기 포화 (무부하).
% 311p·311q의 X1, W1 모형 (10 kVA, 60 Hz, 400/200(/100) V, Yg 결선, 누설 0.02 pu, R_m 100 pu, X_0 0.5 pu, 권선 저항 0.01 pu)에서
% 부하를 떼고 포화 (기본 표)를 켠다. 1차 상 전압은 배율·400·√(2/3)·sin(ωt + (0, −120°, 120°)). 시작 전류와 자속은 0이다.
% CSV 열: t_s, i_a1_A, i_b1_A, i_c1_A, v_ab2_V, v_bc2_V, phi_a_pu, phi_b_pu, phi_c_pu, phi_return_Wb.
% phi_*_pu는 블록 변수 phi (다리 자속 / 자속 기준). phi_return_Wb는 영상 가지 (3다리: X_0 가지, 5다리: 귀환 다리)의 자속이다.
function transformer_cases(output_folder)
% 이름, 바탕 모형, 코어, 전압 배율
cases = {
  'two_winding_transformer_saturation_three_limb_100', 'X1', 'threelimb', 1.0
  'two_winding_transformer_saturation_three_limb_130', 'X1', 'threelimb', 1.3
  'two_winding_transformer_saturation_five_limb_100', 'X1', 'fivelimb', 1.0
  'two_winding_transformer_saturation_five_limb_130', 'X1', 'fivelimb', 1.3
  'three_winding_transformer_saturation_three_limb_130', 'W1', 'threelimb', 1.3};
for k = 1:size(cases, 1)
  model = lib_electrical_converters_simscape([], cases{k,2});
  block = [model '/Transformer'];
  set_param(block, 'CoreType', ['ee.enum.coretype.' cases{k,3}], ...
      'saturation_option', 'ee.enum.transformer_saturation.include');
  loads = find_system(model, 'SearchDepth', 1, 'RegExp', 'on', 'Name', '^Load');
  for q = 1:numel(loads), delete_block(loads{q}); end
  for phase = 'abc'
    source = [model '/Source_' phase];
    set_param(source, 'amp', sprintf('(%s)*%.17g', get_param(source, 'amp'), cases{k,4}));
  end
  set_param(model, 'StopTime', '0.1', 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', 'linspace(0, 0.1, 1001)', ...
      'RelTol', '1e-9', 'AbsTol', '1e-11', 'MaxStep', '1e-5', ...
      'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogLimitData', 'off');
  result = sim(model, 'TimeOut', 600);
  top = result.nuri_log.Transformer;
  children = childIds(top);
  inner = top.(children{contains(children, 'Transfo')});
  names = childIds(inner);
  return_path = inner.(names{startsWith(names, 'Reluctance0')});
  if any(strcmp(childIds(return_path), 'reluctance')), return_path = return_path.reluctance; end
  time = inner.phi.series.time;
  secondary = top.N2.V.series.values('V');
  data = [time, top.i1.series.values('A'), secondary(:,1) - secondary(:,2), secondary(:,2) - secondary(:,3), ...
          inner.phi.series.values, return_path.phi.series.values('Wb')];
  write_samples(output_folder, cases{k,1}, data, linspace(0, 0.1, 1001), ...
      't_s,i_a1_A,i_b1_A,i_c1_A,v_ab2_V,v_bc2_V,phi_a_pu,phi_b_pu,phi_c_pu,phi_return_Wb');
  close_system(model, 0);
end
end

% ---------------------------------------------------------------------------------------------------------------
% H-Bridge. 블록은 기본값 (12 V, 다리 저항 0.1 Ω, 다이오드 0.05 Ω, 10 kHz)이고 부하는 R 2 Ω + L 1 mH다. 출력 −는 접지다.
% PWM 단자: PWM 모드는 0/5 V, 10 kHz, 듀티 0.6 펄스 (t = 0에 켜짐). Averaged 모드는 5 V × 듀티의 상수.
% CSV 열: t_s, v_out_V, i_load_A. 스위칭 시각과 겹치지 않게 (2.5 + 5k) µs에서 기록한다.
function h_bridge_cases(output_folder)
averaged = {'pwm_or_av', 'ee.enum.pwm_or_av.averaged'};
unsmoothed = [averaged {'discontinuous', 'ee.enum.current_profile.discontinuous', 'Rload', '2', 'Lload', '1e-3', 'F', '10'}];
% 이름, 블록 매개변수, 펄스인가, 듀티, REV [V], BRK [V], 시작 전류 [A]
cases = {
  'pwm', {}, true, 0.6, 0, 0, 0
  'averaged_smoothed', averaged, false, 0.6, 0, 0, 0
  'averaged_unsmoothed_10', unsmoothed, false, 0.1, 0, 0, 0
  'averaged_unsmoothed_30', unsmoothed, false, 0.3, 0, 0, 0
  'averaged_unsmoothed_60', unsmoothed, false, 0.6, 0, 0, 0
  'pwm_reverse', {}, true, 0.6, 5, 0, 0
  'pwm_brake', {}, true, 0.6, 0, 5, 3};
for k = 1:size(cases, 1)
  model = new_model('nuri_h_bridge');
  add_block(converter_path('H-Bridge'), [model '/B']);
  if ~isempty(cases{k,2}), set_param([model '/B'], cases{k,2}{:}); end
  bridge = ports(model, 'B'); % LConn = [PWM, REF, REV, BRK], RConn = [+, −]
  ground = ports(model, 'G').LConn(1);
  add_line(model, bridge.LConn(2), ground);
  add_line(model, bridge.RConn(2), ground);
  if cases{k,3}
    add_block('simulink/Sources/Pulse Generator', [model '/duty'], 'Amplitude', '5', 'Period', '1e-4', ...
              'PulseWidth', num2str(100*cases{k,4}));
  else
    add_block('simulink/Sources/Constant', [model '/duty'], 'Value', num2str(5*cases{k,4}));
  end
  voltage_source(model, 'pwm', 'duty', bridge.LConn(1), ground);
  add_block('simulink/Sources/Constant', [model '/rev_V'], 'Value', num2str(cases{k,5}));
  voltage_source(model, 'reverse', 'rev_V', bridge.LConn(3), ground);
  add_block('simulink/Sources/Constant', [model '/brk_V'], 'Value', num2str(cases{k,6}));
  voltage_source(model, 'brake', 'brk_V', bridge.LConn(4), ground);
  resistor_inductor(model, 'load', 2, 1e-3, cases{k,7}, bridge.RConn(1), ground);
  times = (0:999)*5e-6 + 2.5e-6;
  log = run_model(model, 5e-3, 1e-6, times);
  data = [log.B.v2.series.time, log.B.v2.series.values('V'), log.load_L.i_L.series.values('A')];
  write_samples(output_folder, ['h_bridge_' cases{k,1}], data, times, 't_s,v_out_V,i_load_A');
  close_system(model, 0);
end
end

% ---------------------------------------------------------------------------------------------------------------
% Average-Value Voltage Source Converter (단상, 3상). 직류 쪽은 400 V 전압원과 직렬 저항, − 단자는 접지다.
% 변조파 진폭은 m(t) = 0.5 (t < 40 ms), 0.9 (t > 60 ms), 그 사이는 직선이다 (정상 → 과도 → 정상). 60 Hz.
% 단상: 직렬 저항 0.5 Ω, 부하 10 Ω + 10 mH (A에서 접지로), B는 접지.
%   변조파 입력 (ModWave)은 R2026a에서 전역 풀이기로 초기화가 안 된다. 국소 풀이기 (사다리꼴, 10 µs)로 푼다.
%   크기·위상 입력 (Vt = 200 m(t) V 실효, ph = 0.3 rad)은 전역 풀이기로 푼다.
%   CSV 열: t_s, v_dc_V, i_dc_A, v_ab_V, i_a_A (변환기에서 나가는 쪽이 +), p_ac_W.
% 3상: 직렬 저항 1 Ω, 부하 10/15/25 Ω + 10 mH를 접지로. 'fixed'는 기본값 (고정 손실 1 W).
%   'coefficients'는 손실 계수식과 변조파 진폭 1.5 m(t) (포화 포함).
%   CSV 열: t_s, v_dc_V, i_dc_A, v_a_V, v_b_V, v_c_V, i_a_A, i_b_A, i_c_A, p_ac_W.
function converter_cases(output_folder)
magnitude = '(0.5 + 0.4*(u-0.04)/0.02*(u>0.04)*(u<=0.06) + 0.4*(u>0.06))';
times = linspace(0, 0.1, 1001);
single = ['Average-Value' newline 'Voltage Source' newline 'Converter'];
for angle_input = [false true]
  model = new_model('nuri_average_converter');
  add_block(converter_path(single), [model '/B']);
  if angle_input
    set_param([model '/B'], 'input_option', 'ee.enum.converters.inputOption.MagAngle');
    signal(model, 'Vt', {['200*' magnitude]}, 'V');
    signal(model, 'ph', {'0.3 + 0*u'}, 'rad');
    names = {'Vt', 'ph'};
    name = 'average_value_converter_single_phase_magnitude';
  else
    signal(model, 'wave', {[magnitude '*sin(2*pi*60*u)']}, '1');
    names = {'wave'};
    name = 'average_value_converter_single_phase_wave';
    set_param([model '/S'], 'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_TRAPEZOIDAL_ADVANCER', ...
              'LocalSolverSampleTime', '1e-5', 'DoFixedCost', 'off');
  end
  block = ports(model, 'B'); % LConn = [신호, A, B], RConn = [+, −]
  for q = 1:numel(names), add_line(model, ports(model, names{q}).RConn(1), block.LConn(q)); end
  ground = ports(model, 'G').LConn(1);
  direct_source(model, 400, 0.5, block.RConn(1), block.RConn(2), ground);
  resistor_inductor(model, 'load', 10, 1e-2, 0, block.LConn(end-1), ground);
  add_line(model, block.LConn(end), ground);
  log = run_model(model, 0.1, 1e-5, times);
  b = log.B;
  value = @(node) node.series.values;
  voltage = value(b.a.v) - value(b.b.v);
  data = [b.idc.series.time, value(b.p.v) - value(b.n.v), value(b.idc), voltage, -value(b.iac), -voltage.*value(b.iac)];
  write_samples(output_folder, name, data, times, 't_s,v_dc_V,i_dc_A,v_ab_V,i_a_A,p_ac_W');
  close_system(model, 0);
end

cases = {
  'fixed', {}, '1'
  'coefficients', {'losses_parameterization', 'ee.enum.converters.losses.coefficients'}, '1.5'};
for k = 1:size(cases, 1)
  model = new_model('nuri_average_converter');
  add_block(converter_path([single newline '(Three-Phase)']), [model '/B'], 'port_option', 'ee.enum.threePhasePort.expanded');
  if ~isempty(cases{k,2}), set_param([model '/B'], cases{k,2}{:}); end
  phases = {'', ' - 2*pi/3', ' + 2*pi/3'};
  expressions = cellfun(@(shift) [cases{k,3} '*' magnitude '*sin(2*pi*60*u' shift ')'], phases, 'UniformOutput', false);
  signal(model, 'wave', expressions, '1');
  block = ports(model, 'B'); % LConn = [ModWave, a, b, c], RConn = [+, −]
  add_line(model, ports(model, 'wave').RConn(1), block.LConn(1));
  ground = ports(model, 'G').LConn(1);
  direct_source(model, 400, 1, block.RConn(1), block.RConn(2), ground);
  load_Ohm = [10 15 25];
  for p = 1:3, resistor_inductor(model, sprintf('load%d', p), load_Ohm(p), 1e-2, 0, block.LConn(1+p), ground); end
  log = run_model(model, 0.1, 1e-5, times);
  b = log.B;
  value = @(node) node.series.values;
  voltage = [value(b.a.v), value(b.b.v), value(b.c.v)];
  current = -value(b.I);
  data = [b.idc.series.time, value(b.p.v) - value(b.n.v), value(b.idc), voltage, current, sum(voltage.*current, 2)];
  write_samples(output_folder, ['average_value_converter_three_phase_' cases{k,1}], data, times, ...
      't_s,v_dc_V,i_dc_A,v_a_V,v_b_V,v_c_V,i_a_A,i_b_A,i_c_A,p_ac_W');
  close_system(model, 0);
end
end

% ---------------------------------------------------------------------------------------------------------------
% 모형 부품.
function path = converter_path(block)
path = ['ee_lib/Semiconductors &' newline 'Converters/Converters/' block];
end

function handles = ports(model, name)
handles = get_param([model '/' name], 'PortHandles');
end

function model = new_model(model)
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/S']);
add_line(model, ports(model, 'S').RConn(1), ports(model, 'G').LConn(1));
end

% Simulink 신호 → 전압원. source는 신호 블록 이름이다.
function voltage_source(model, name, source, positive, negative)
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', 'V');
add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', [model '/' name '_source']);
add_line(model, [source '/1'], [name '_ps/1']);
element = ports(model, [name '_source']);
add_line(model, ports(model, [name '_ps']).RConn(1), element.RConn(1));
add_line(model, element.LConn(1), positive);
add_line(model, element.RConn(2), negative);
end

% 시각 u의 식 (여러 개면 벡터) → 물리 신호. 변환 블록 이름이 name이다.
function signal(model, name, expressions, unit)
count = numel(expressions);
add_block('simulink/Sources/Clock', [model '/' name '_clock']);
add_block('simulink/Signal Routing/Mux', [model '/' name '_mux'], 'Inputs', num2str(count));
add_block('nesl_utility/Simulink-PS Converter', [model '/' name], 'Unit', unit);
for q = 1:count
  part = sprintf('%s_f%d', name, q);
  add_block('simulink/User-Defined Functions/Fcn', [model '/' part], 'Expr', expressions{q});
  add_line(model, [name '_clock/1'], [part '/1']);
  add_line(model, [part '/1'], sprintf('%s_mux/%d', name, q));
end
add_line(model, [name '_mux/1'], [name '/1']);
end

function direct_source(model, voltage_V, resistance_Ohm, positive, negative, ground)
add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', [model '/dc'], 'v0', num2str(voltage_V));
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/dc_R'], 'R', num2str(resistance_Ohm));
add_line(model, ports(model, 'dc').LConn(1), ports(model, 'dc_R').LConn(1));
add_line(model, ports(model, 'dc_R').RConn(1), positive);
add_line(model, ports(model, 'dc').RConn(1), negative);
add_line(model, negative, ground);
end

function resistor_inductor(model, name, resistance_Ohm, inductance_H, current_A, positive, negative)
elements = 'fl_lib/Electrical/Electrical Elements/';
add_block([elements 'Resistor'], [model '/' name '_R'], 'R', num2str(resistance_Ohm));
add_block([elements 'Inductor'], [model '/' name '_L'], 'l', num2str(inductance_H), 'r', '0', 'g', '0', ...
          'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', num2str(current_A));
add_line(model, positive, ports(model, [name '_R']).LConn(1));
add_line(model, ports(model, [name '_R']).RConn(1), ports(model, [name '_L']).LConn(1));
add_line(model, ports(model, [name '_L']).RConn(1), negative);
end

function log = run_model(model, stop_s, step_s, times)
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode23t', 'RelTol', '1e-9', 'AbsTol', '1e-11', ...
          'MaxStep', num2str(step_s, 17), 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', mat2str(times, 17), ...
          'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogLimitData', 'off', ...
          'ReturnWorkspaceOutputs', 'on');
result = sim(model, 'TimeOut', 600);
log = result.nuri_log;
end

% ---------------------------------------------------------------------------------------------------------------
% 풀이기가 멈춘 시각 가운데 정한 시각만 쓴다 (보간하지 않는다).
function write_samples(output_folder, name, data, times, header)
rows = zeros(numel(times), 1);
for k = 1:numel(times)
  [distance, rows(k)] = min(abs(data(:,1) - times(k)));
  if distance > 1e-12 + 1e-12*abs(times(k)), error('%s: 시각 %g의 점이 없다.', name, times(k)); end
end
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_' name '.csv']), 'w');
fprintf(file, '%s\n', header);
fprintf(file, [strjoin(repmat({'%.15g'}, 1, size(data, 2)), ',') '\n'], data(rows, :)');
fclose(file);
fprintf('%s: %d점을 썼다 (끝 시각 %g).\n', name, numel(times), data(end, 1));
end
