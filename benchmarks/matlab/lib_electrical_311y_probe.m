function lib_electrical_311y_probe(output_folder, selected)
% 작업 311y: 동기기 3종, 사이리스터, LDMOS, N채널 IGBT, 완전 차동 연산증폭기를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_311y_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_311y_probe(output_folder, selected) -> 고른 묶음만 쓴다 ({'A','B','C','D','E','F','G'})
% 파일 이름: simscape_lib_electrical_311y_<사례>.csv. 첫 열은 t [s]이고, 나머지 열의 이름은 첫 줄에 있다 (이름 끝이 단위).
% 풀이기: ode23t (가변 걸음), RelTol 1e-8, AbsTol 1e-10. Simscape 국소 풀이기는 쓰지 않는다.
% ode23t가 걸음을 지나치게 줄이는 사례는 다른 풀이기를 쓴다: 정상 상태 무부하 동기기는 ode15s, 연산증폭기 열린 루프는 daessc.
% 결과 설명: docs/problems/311y-pc-probe.md
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {'A', 'B', 'C', 'D', 'E', 'F', 'G'}; end
warning('off', 'all');
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
groups = {'A', @round_rotor_cases; 'B', @salient_pole_cases; 'C', @simplified_cases; 'D', @thyristor_cases; ...
          'E', @ldmos_cases; 'F', @igbt_cases; 'G', @opamp_cases};
for k = 1:size(groups, 1)
  if ~any(strcmp(selected, groups{k,1})), continue; end
  groups{k,2}(output_folder);
end
end

% 사례 하나를 돌린다. 실패하면 오류 글을 찍고 다음 사례로 간다.
function attempt(name, action)
try
  action();
catch problem
  fprintf('실패 %s: %s\n', name, problem.getReport('extended', 'hyperlinks', 'off'));
end
bdclose('nuri_311y');
end

% ---------------------------------------------------------------------------------------------------------------
% A, B. 동기기. 10 kVA, 400 V, 50 Hz, 극쌍 2, 기본 매개변수 (fundamental), 영상 성분 포함, 포화 없음, 중성점 접지.
% 회전자는 정격 기계 속도 2π·50/2 rad/s로 돈다. 케이스 C는 접지다. fd−는 접지다.
% 초기화 옵션은 mechanical (회전자 각과 자속 목표값)이고, 정한 값을 모두 High로 준다.
% 계자 전압은 t = 0부터 상수 = 배율·R_fd·i_base (정상 상태에서 정격 전압을 내는 값)이다.
% CSV 열: t, v_a_V, v_b_V, v_c_V, i_fd_A (fd+로 들어감), torque_R_Nm (축에서 R로 들어감), i_a_A, i_b_A, i_c_A (기계에서 나감),
%         psi_d_pu, psi_q_pu, psi_fd_pu, psi_1d_pu, psi_1q_pu, (원통형: psi_2q_pu).
function round_rotor_cases(output_folder)
block = ['ee_lib/Electromechanical/Synchronous/Synchronous Machine' newline 'Round Rotor'];
p = struct('Ladu', 1.66, 'Lfd', 0.165, 'Rfd', 0.0006, 'baseIfd', 1300);
states = {'pu_psid', 'pu_psiq', 'pu_psifd', 'pu_psi1d', 'pu_psi1q', 'pu_psi2q'};
machine_group(output_folder, 'A', 'sm_round', block, p, states);
end

function salient_pole_cases(output_folder)
block = ['ee_lib/Electromechanical/Synchronous/Synchronous Machine' newline 'Salient Pole'];
p = struct('Ladu', 0.9, 'Lfd', 0.2571, 'Rfd', 0.0006, 'baseIfd', 1000);
states = {'pu_psid', 'pu_psiq', 'pu_psifd', 'pu_psi1d', 'pu_psi1q'};
machine_group(output_folder, 'B', 'sm_salient', block, p, states);
end

function machine_group(output_folder, letter, name, block, p, states)
rated_field_V = field_voltage(p);
none = {};
zero = zeros(1, numel(states));
% 무부하 정격 전압의 정상 상태 자속: psi_d = psi_1d = 1, psi_fd = (Ladu + Lfd)/Ladu
steady = zero;
steady([1 4]) = 1;
steady(3) = (p.Ladu + p.Lfd)/p.Ladu;
% 이름, 부하 [Ω], 끝 시각 [s], 시작 자속, 계자 전압 배율, 바꾸는 매개변수
cases = {
  [letter '1_' name '_open'], 1e6, 3, zero, 1, none
  [letter '1s_' name '_open_steady_start'], 1e6, 0.1, steady, 1, none
  [letter '2_' name '_load10'], 10, 2, zero, 1, none
  [letter '2s_' name '_load10_steady_start'], 10, 2, steady, 1, none};
if letter == 'A'
  % A3: 계자 회로 입력 지정 방법을 전류 → 전압으로 바꾼다. 전압 기준은 전류 방식이 준 값과 기본값 두 가지다.
  voltage = {'fieldCircuitParameterization_option', 'ee.enum.sm.fieldparameterization.voltage'};
  cases = [cases; {
    ['A3a_' name '_open_field_voltage_same'], 1e6, 0.1, steady, 1, [voltage {'baseEfd', num2str(rated_field_V, 17)}]
    ['A3b_' name '_open_field_voltage_default'], 1e6, 0.1, steady, 92.95/rated_field_V, voltage}];
end
for k = 1:size(cases, 1)
  attempt(cases{k,1}, @() machine_case(output_folder, block, states, rated_field_V, cases(k,:)));
end
end

% 계자 회로 기준 (상호 pu): i_base = Ladu·baseIfd, v_base = S/i_base. 정격 무부하 계자 전압 = Rfd/Ladu·v_base.
function voltage_V = field_voltage(p)
base_A = p.Ladu*p.baseIfd;
base_V = 1e4/base_A;
voltage_V = p.Rfd/p.Ladu*base_V;
end

function machine_case(output_folder, block, states, rated_field_V, row)
[name, load_Ohm, stop_s, start, scale, extra] = row{:};
model = new_model();
target = {};
for k = 1:numel(states), target = [target, high_target(states{k}, start(k))]; end %#ok<AGROW>
add_block(block, [model '/M'], 'port_option', 'ee.enum.threePhasePort.expanded', ...
    'SRated', '1e4', 'VRated', '400', 'FRated', '50', 'nPolePairs', '2', ...
    'initialization_option', 'ee.enum.sm.initialization.mechanical');
set_param([model '/M'], target{:}, 'angular_position_diff_specify', 'on', 'angular_position_diff_priority', 'High', ...
    'angular_position_diff', '0', 'angular_position_diff_unit', 'deg');
if ~isempty(extra), set_param([model '/M'], extra{:}); end
machine = ports(model, 'M'); % LConn = [fd+, fd−, R, C], RConn = [pu, a, b, c, n]
ground = ports(model, 'G').LConn(1);
wire(model, machine.LConn(2), ground);
direct_voltage(model, 'field', scale*rated_field_V, machine.LConn(1), ground);
shaft(model, machine.LConn(3), machine.LConn(4), 2*pi*50/2);
star_load(model, machine.RConn(2:4), ground, load_Ohm);
wire(model, machine.RConn(5), ground);
times = (0:round(stop_s/1e-3))*1e-3;
solver = 'ode23t';
if load_Ohm > 1e3 && start(1) > 0, solver = 'ode15s'; end
log = run_model(model, stop_s, 1e-3, times, solver);
fluxes = cell(1, numel(states));
labels = cell(1, numel(states));
for k = 1:numel(states)
  fluxes{k} = log.M.(states{k}).series.values;
  labels{k} = [strrep(states{k}, 'pu_psi', 'psi_') '_pu'];
end
[voltage, current, torque] = machine_terminals(log, load_Ohm);
data = [log.field.i.series.time, voltage, -log.field.i.series.values('A'), torque, current, fluxes{:}];
write_samples(output_folder, name, data, times, ...
    ['t,v_a_V,v_b_V,v_c_V,i_fd_A,torque_R_Nm,i_a_A,i_b_A,i_c_A,' strjoin(labels, ',')]);
end

% ---------------------------------------------------------------------------------------------------------------
% C. 단순 동기기. SI 매개변수: 10 kVA, 400 V, 50 Hz, 극쌍 2, R 0.05 Ω, L 2 mH. E_si = 300 V 상수. 시작 자속 0, 회전자 각 0.
% CSV 열: t, v_a_V, v_b_V, v_c_V, i_a_A, i_b_A, i_c_A (기계에서 나감), torque_R_Nm (축에서 R로 들어감), psi_d_pu, psi_q_pu, psi_0_pu.
function simplified_cases(output_folder)
cases = {'C1_simplified_open', 1e6, 0.1; 'C2_simplified_load10', 10, 0.1};
for k = 1:size(cases, 1)
  attempt(cases{k,1}, @() simplified_case(output_folder, cases{k,:}));
end
end

function simplified_case(output_folder, name, load_Ohm, stop_s)
model = new_model();
states = {'pu_psid', 'pu_psiq', 'pu_psi0'};
target = {};
for k = 1:3, target = [target, high_target(states{k}, 0)]; end %#ok<AGROW>
add_block(['ee_lib/Electromechanical/Synchronous/Simplified' newline 'Synchronous Machine'], [model '/M'], ...
    'port_option', 'ee.enum.threePhasePort.expanded', 'SRated', '1e4', 'VRated', '400', 'FRated', '50', ...
    'nPolePairs', '2', 'param_unit', 'ee.enum.unit.si', 'R_si', '0.05', 'L_si', '2e-3', ...
    'initialization_option', 'ee.enum.sm.initialization.mechanical');
set_param([model '/M'], target{:}, 'angular_position_diff_specify', 'on', 'angular_position_diff_priority', 'High', ...
    'angular_position_diff', '0', 'angular_position_diff_unit', 'deg');
machine = ports(model, 'M'); % LConn = [E_si, R, C], RConn = [pu, a, b, c, n]
ground = ports(model, 'G').LConn(1);
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/E'], 'constant', '300', 'constant_unit', 'V');
wire(model, ports(model, 'E').RConn(1), machine.LConn(1));
shaft(model, machine.LConn(2), machine.LConn(3), 2*pi*50/2);
star_load(model, machine.RConn(2:4), ground, load_Ohm);
wire(model, machine.RConn(5), ground);
times = (0:round(stop_s/1e-4))*1e-4;
log = run_model(model, stop_s, 1e-4, times);
[voltage, current, torque] = machine_terminals(log, load_Ohm);
fluxes = cellfun(@(state) log.M.(state).series.values, states, 'UniformOutput', false);
data = [log.load1.v.series.time, voltage, current, torque, fluxes{:}];
write_samples(output_folder, name, data, times, ...
    't,v_a_V,v_b_V,v_c_V,i_a_A,i_b_A,i_c_A,torque_R_Nm,psi_d_pu,psi_q_pu,psi_0_pu');
end

function [voltage, current, torque] = machine_terminals(log, load_Ohm)
voltage = [log.load1.v.series.values('V'), log.load2.v.series.values('V'), log.load3.v.series.values('V')];
current = voltage/load_Ohm;
torque = log.torque_sensor.t.series.values('N*m');
end

% ---------------------------------------------------------------------------------------------------------------
% D. 사이리스터 (기본값). 모델 선택: equations (기본), tabulated (표).
% 표 모델의 켜짐 특성은 우리가 정한 점이다: V_T = [0.7 0.95 1.2 1.6 2.1] V, I_T = [0.01 0.2 0.7 1.7 3] A.
% D1: 양극 전원 50 V (정상 상태에서 시작), 1 ms부터 100 µs 동안 −50 V로 직선. 100 Ω 직렬.
%     게이트 전류 10 mA, 0.1~0.2 ms (오르내림 1 µs). 게이트-음극 외부 저항은 없다.
% D1r: D1과 같지만 양극 전원을 0~50 µs 동안 0 → 50 V로 올리고 상태 0에서 시작한다.
% D1k: D1r에 게이트-음극 외부 저항 1 kΩ (매개변수 R_GK의 시험 조건)을 단다.
%     CSV 열: t, v_supply_V, i_G_in_A, i_A_A, v_AK_V, v_GK_V.
% 표 모델 (이름 끝 _table)은 외부 저항이 있을 때만 잰다. 게이트를 전류원만으로 구동하면 게이트 전압이 발산한다.
% D2: v_AK = 0에서 게이트 전류를 0 → 10 mA로 1 s 동안 올린다. 그 뒤 v_AK를 0 → 2 V로 10 s 동안 직선으로 올린다.
%     D2k는 게이트-음극 외부 저항 1 kΩ을 단다. CSV 열: t, v_AK_V, i_A_A, v_GK_V.
function thyristor_cases(output_folder)
equations = 'ee.enum.semiconductors.thyristorModelType.equations';
table = 'ee.enum.semiconductors.thyristorModelType.tabulated';
% 이름, 모델, 정상 상태 시작, 게이트-음극 외부 저항 [Ω]
pulses = {
  'D1_thyristor_pulse', equations, 'on', Inf
  'D1r_thyristor_pulse_ramp', equations, 'off', Inf
  'D1k_thyristor_pulse_ramp_rgk1k', equations, 'off', 1e3
  'D1k_thyristor_pulse_ramp_rgk1k_table', table, 'off', 1e3};
for k = 1:size(pulses, 1), attempt(pulses{k,1}, @() thyristor_pulse(output_folder, pulses{k,:})); end
sweeps = {
  'D2_thyristor_static', equations, Inf
  'D2k_thyristor_static_rgk1k', equations, 1e3
  'D2k_thyristor_static_rgk1k_table', table, 1e3};
for k = 1:size(sweeps, 1), attempt(sweeps{k,1}, @() thyristor_static(output_folder, sweeps{k,:})); end
end

function thyristor_pulse(output_folder, name, option, steady_start, gate_cathode_Ohm)
model = new_model();
set_param([model '/S'], 'DoDC', steady_start);
supply = [0 0; 5e-5 50; 1e-3 50; 1.1e-3 -50; 2e-3 -50];
if strcmp(steady_start, 'on'), supply(1,2) = 50; end
add_block(semiconductor_path('Thyristor'), [model '/T'], 'model_type', option, ...
    'VT_vec', '[0.7, 0.95, 1.2, 1.6, 2.1]', 'IT_vec', '[0.01, 0.2, 0.7, 1.7, 3]');
device = ports(model, 'T'); % LConn = G, RConn = [A, K]
ground = ports(model, 'G').LConn(1);
wire(model, device.RConn(2), ground);
driven_source(model, 'supply', 'Voltage', supply, [], ground);
resistor(model, 'anode_R', 100, ports(model, 'supply').LConn(1), device.RConn(1));
driven_source(model, 'gate', 'Current', [0 0; 1e-4 0; 1.01e-4 0.01; 2e-4 0.01; 2.01e-4 0; 2e-3 0], device.LConn(1), ground);
if isfinite(gate_cathode_Ohm), resistor(model, 'gate_cathode_R', gate_cathode_Ohm, device.LConn(1), ground); end
times = (0:2000)*1e-6;
log = run_model(model, 2e-3, 1e-6, times);
data = [log.anode_R.i.series.time, log.supply.v.series.values('V'), log.gate.i.series.values('A'), log.anode_R.i.series.values('A'), ...
        log.T.vak.series.values('V'), log.T.vgk.series.values('V')];
write_samples(output_folder, name, data, times, 't,v_supply_V,i_G_in_A,i_A_A,v_AK_V,v_GK_V');
end

function thyristor_static(output_folder, name, option, gate_cathode_Ohm)
model = new_model();
add_block(semiconductor_path('Thyristor'), [model '/T'], 'model_type', option, ...
    'VT_vec', '[0.7, 0.95, 1.2, 1.6, 2.1]', 'IT_vec', '[0.01, 0.2, 0.7, 1.7, 3]');
device = ports(model, 'T');
ground = ports(model, 'G').LConn(1);
wire(model, device.RConn(2), ground);
driven_source(model, 'supply', 'Voltage', [0 0; 1 0; 11 2], device.RConn(1), ground);
driven_source(model, 'gate', 'Current', [0 0; 1 0.01; 11 0.01], device.LConn(1), ground);
if isfinite(gate_cathode_Ohm), resistor(model, 'gate_cathode_R', gate_cathode_Ohm, device.LConn(1), ground); end
times = (0:440)*0.025;
log = run_model(model, 11, 0.025, times);
data = [log.supply.v.series.time, log.supply.v.series.values('V'), into_positive(log.supply), log.T.vgk.series.values('V')];
write_samples(output_folder, name, data, times, 't,v_AK_V,i_A_A,v_GK_V');
end

% ---------------------------------------------------------------------------------------------------------------
% E, F. LDMOS (N, P)와 N채널 IGBT. 기본값.
% 정특성: 게이트 전압 상수 4개, 출력 전압은 10 s 동안 직선. CSV 열: t, 출력 전압, 게이트 전압별 전류 (소자로 들어감).
% 스위칭: 정상 상태에서 시작한다. 게이트 전원이 켜지고 (E: 1 µs, F: 10 µs) 꺼진다 (E: 3 µs, F: 25 µs). 게이트 저항 10 Ω.
%   게이트 전원은 10 ns 동안 직선으로 바뀐다 (폭이 0인 계단에서는 LDMOS의 과도 초기화가 수렴하지 않는다).
%   CSV 열: t, v_gate_supply_V, v_GS_V, v_DS_V, i_D_A, i_G_A (IGBT는 GE, CE, C). 전류는 저항에서 잰 값 (단자로 들어감).
function ldmos_cases(output_folder)
kinds = {'N', 1; 'P', -1};
for k = 1:2
  path = semiconductor_path([kinds{k,1} '-Channel LDMOS FET']);
  sign_ = kinds{k,2};
  name = ['E_ldmos_' lower(kinds{k,1})];
  attempt(name, @() transistor_static(output_folder, [name '_static'], path, sign_*[2 4 6 8], sign_*20, 'v_DS_V', 'i_D_A_vGS'));
  if k == 1, attempt(name, @() ldmos_internal(output_folder, [name '_static_internal'], path)); end
  attempt(name, @() transistor_switching(output_folder, [name '_switching'], path, sign_*10, sign_*20, 10, [1e-6 3e-6 5e-6], 2.5e-9, ...
      't,v_gate_supply_V,v_GS_V,v_DS_V,i_D_A,i_G_A'));
end
end

% N채널 정특성에서 블록이 기록하는 내부 전압. CSV 열: t, v_DS_V, 그리고 v_GS = 2, 4, 6, 8 V마다
%   Vdb, Vkb (채널과 드리프트 영역의 경계), Vsb, Vgb [V], QG/Cox, QD/Cox [V].
function ldmos_internal(output_folder, name, path)
times = (0:400)*0.025;
variables = {'Vdb', 'Vkb', 'Vsb', 'Vgb', 'QGoverCox', 'QDoverCox'};
data = [];
header = 't,v_DS_V';
for gate_V = [2 4 6 8]
  log = static_log(path, gate_V, 20, times);
  recorded = log.supply.v.series.time;
  rows = sample_rows(recorded, times, name);
  if isempty(data), voltage = log.supply.v.series.values('V'); data = [recorded(rows), voltage(rows)]; end
  for q = 1:numel(variables)
    value = log.T.(variables{q}).series.values('V');
    data = [data, value(rows)]; %#ok<AGROW>
    header = sprintf('%s,%s_V_vGS_%g', header, variables{q}, gate_V);
  end
end
write_samples(output_folder, name, data, times, header);
end

function igbt_cases(output_folder)
path = semiconductor_path('N-Channel IGBT');
attempt('F_igbt_static', @() transistor_static(output_folder, 'F_igbt_static', path, [8 10 12 15], 5, 'v_CE_V', 'i_C_A_vGE'));
attempt('F_igbt_switching', @() transistor_switching(output_folder, 'F_igbt_switching', path, 15, 300, 30, [1e-5 2.5e-5 4e-5], 2e-8, ...
    't,v_gate_supply_V,v_GE_V,v_CE_V,i_C_A,i_G_A'));
end

function transistor_static(output_folder, name, path, gates_V, final_V, voltage_label, current_label)
times = (0:400)*0.025;
data = [];
header = ['t,' voltage_label];
for k = 1:numel(gates_V)
  log = static_log(path, gates_V(k), final_V, times);
  part = [log.supply.v.series.time, log.supply.v.series.values('V'), into_positive(log.supply)];
  part = part(sample_rows(part(:,1), times, name), :);
  if isempty(data), data = part(:, 1:2); end
  data = [data, part(:,3)]; %#ok<AGROW>
  header = sprintf('%s,%s_%s', header, current_label, strrep(num2str(gates_V(k)), '-', 'm'));
end
write_samples(output_folder, name, data, times, header);
end

function log = static_log(path, gate_V, final_V, times)
model = new_model();
set_param([model '/S'], 'DoDC', 'on');
add_block(path, [model '/T']);
device = ports(model, 'T'); % LConn = G, RConn = [D, S] 또는 [C, E]
ground = ports(model, 'G').LConn(1);
wire(model, device.RConn(2), ground);
direct_voltage(model, 'gate', gate_V, device.LConn(1), ground);
driven_source(model, 'supply', 'Voltage', [0 0; 10 final_V], device.RConn(1), ground);
log = run_model(model, 10, 0.025, times);
end

function transistor_switching(output_folder, name, path, gate_V, supply_V, load_Ohm, events_s, step_s, header)
model = new_model();
set_param([model '/S'], 'DoDC', 'on');
add_block(path, [model '/T']);
device = ports(model, 'T');
ground = ports(model, 'G').LConn(1);
wire(model, device.RConn(2), ground);
[on_s, off_s, stop_s] = deal(events_s(1), events_s(2), events_s(3));
driven_source(model, 'gate', 'Voltage', [0 0; on_s 0; on_s+1e-8 gate_V; off_s gate_V; off_s+1e-8 0; stop_s 0], [], ground);
resistor(model, 'gate_R', 10, ports(model, 'gate').LConn(1), device.LConn(1));
direct_voltage(model, 'supply', supply_V, [], ground);
resistor(model, 'load_R', load_Ohm, ports(model, 'supply').LConn(1), device.RConn(1));
times = (0:round(stop_s/step_s))*step_s;
log = run_model(model, stop_s, step_s, times);
gate = log.gate.v.series.values('V');
data = [log.gate.v.series.time, gate, gate - log.gate_R.v.series.values('V'), ...
        supply_V - log.load_R.v.series.values('V'), log.load_R.i.series.values('A'), log.gate_R.i.series.values('A')];
write_samples(output_folder, name, data, times, header);
end

% ---------------------------------------------------------------------------------------------------------------
% G. 완전 차동 연산증폭기 (기본값).
% G1: 닫힌 루프. +입력과 −입력에 1 kΩ, 되먹임 10 kΩ (출력− → +입력, 출력+ → −입력). 입력은 ±0.05 V·sin(2π·1000t). cm 단자는 0 V.
% G1b: 같은 회로, cm 단자 0.5 V. G1c: 같은 회로, cm 단자 개방.
%   CSV 열: t, v_in_diff_V, v_out_p_V, v_out_n_V, v_p_V, v_n_V, v_cm_V.
% G1d: G1c와 같지만 음의 공급 전압을 −3 V로 바꾼다.
% 열린 루프 (출력 무부하). 직선 입력은 0 → 처음 값 (0.2 ms까지) → 마지막 값 (1 ms까지)이다:
% G2: 차동 입력 v_p = −v_n = −1.5 → 1.5 mV, cm 0 V. G2b: ±3 mV, cm 0.5 V. G2c: ±6 mV, cm 2 V.
% G3: 입력 0 V, cm 단자 −6 → 6 V. G4: 두 입력을 함께 −2 → 2 V, cm 0 V.
% G5: 차동 입력 0 → 1 mV 계단 (1 ns에). G6: 0 → 100 mV 계단 (슬루와 제한).
%   CSV 열: t, v_p_V, v_n_V, v_cm_V, v_out_p_V, v_out_n_V, i_p_A, i_n_A, i_cm_A (단자로 들어감).
function opamp_cases(output_folder)
attempt('G1', @() opamp_closed(output_folder, 'G1_opamp_closed_loop', 0, -5));
attempt('G1b', @() opamp_closed(output_folder, 'G1b_opamp_closed_loop_cm05', 0.5, -5));
attempt('G1c', @() opamp_closed(output_folder, 'G1c_opamp_closed_loop_cm_open', NaN, -5));
attempt('G1d', @() opamp_closed(output_folder, 'G1d_opamp_closed_loop_cm_open_supply_m3', NaN, -3));
T = 1e-3;
ramp = @(first, last) [0 0; T/5 first; T last];
fixed = @(level) [0 level; T level];
attempt('G2', @() opamp_open(output_folder, 'G2_opamp_differential_sweep', ramp(-1.5e-3, 1.5e-3), ramp(1.5e-3, -1.5e-3), fixed(0), T, 400));
attempt('G2b', @() opamp_open(output_folder, 'G2b_opamp_differential_sweep_cm05', ramp(-3e-3, 3e-3), ramp(3e-3, -3e-3), fixed(0.5), T, 400));
attempt('G3', @() opamp_open(output_folder, 'G3_opamp_cm_port_sweep', fixed(0), fixed(0), ramp(-6, 6), T, 400));
attempt('G2c', @() opamp_open(output_folder, 'G2c_opamp_differential_sweep_cm2', ramp(-6e-3, 6e-3), ramp(6e-3, -6e-3), fixed(2), T, 400));
attempt('G4', @() opamp_open(output_folder, 'G4_opamp_cm_input_sweep', ramp(-2, 2), ramp(-2, 2), fixed(0), T, 400));
stop_s = 5e-9;
step_ = @(level) [0 0; 1e-9 0; 1e-9 level; stop_s level];
attempt('G5', @() opamp_open(output_folder, 'G5_opamp_step_1mV', step_(5e-4), step_(-5e-4), [0 0; stop_s 0], stop_s, 500));
attempt('G6', @() opamp_open(output_folder, 'G6_opamp_step_100mV', step_(5e-2), step_(-5e-2), [0 0; stop_s 0], stop_s, 500));
end

function path = opamp_path()
path = ['ee_lib/Integrated Circuits/Fully Differential' newline 'Op-Amp'];
end

function opamp_closed(output_folder, name, common_V, negative_supply_V)
model = new_model();
add_block(opamp_path(), [model '/U'], 'Vs_neg', num2str(negative_supply_V));
amplifier = ports(model, 'U'); % LConn = [−, cm, +], RConn = [출력+, 출력−]
ground = ports(model, 'G').LConn(1);
sine_source(model, 'in_p', 0.05, 1000, ground);
sine_source(model, 'in_n', -0.05, 1000, ground);
resistor(model, 'R1p', 1e3, ports(model, 'in_p').LConn(1), amplifier.LConn(3));
resistor(model, 'R1n', 1e3, ports(model, 'in_n').LConn(1), amplifier.LConn(1));
resistor(model, 'R2p', 1e4, amplifier.RConn(2), amplifier.LConn(3));
resistor(model, 'R2n', 1e4, amplifier.RConn(1), amplifier.LConn(1));
if ~isnan(common_V), direct_voltage(model, 'common', common_V, amplifier.LConn(2), ground); end
stop_s = 2e-3;
times = (0:1000)*2e-6;
probes(model, {'p', 'n', 'cm', 'op', 'on'}, [amplifier.LConn([3 1 2]) amplifier.RConn], ground);
log = run_model(model, stop_s, 2e-6, times);
v = @(node) log.(['probe_' node]).V.series.values('V');
data = [log.in_p.v.series.time, log.in_p.v.series.values('V') - log.in_n.v.series.values('V'), ...
        v('op'), v('on'), v('p'), v('n'), v('cm')];
write_samples(output_folder, name, data, times, 't,v_in_diff_V,v_out_p_V,v_out_n_V,v_p_V,v_n_V,v_cm_V');
end

function opamp_open(output_folder, name, positive, negative, common, stop_s, count)
model = new_model();
add_block(opamp_path(), [model '/U']);
amplifier = ports(model, 'U');
ground = ports(model, 'G').LConn(1);
driven_source(model, 'in_p', 'Voltage', positive, amplifier.LConn(3), ground);
driven_source(model, 'in_n', 'Voltage', negative, amplifier.LConn(1), ground);
driven_source(model, 'in_cm', 'Voltage', common, amplifier.LConn(2), ground);
probes(model, {'op', 'on'}, amplifier.RConn, ground);
times = (0:count)*(stop_s/count);
log = run_model(model, stop_s, stop_s/count, times, 'daessc');
source = @(node) log.(node).v.series.values('V');
data = [log.in_p.v.series.time, source('in_p'), source('in_n'), source('in_cm'), ...
        log.probe_op.V.series.values('V'), log.probe_on.V.series.values('V'), ...
        into_positive(log.in_p), into_positive(log.in_n), into_positive(log.in_cm)];
write_samples(output_folder, name, data, times, 't,v_p_V,v_n_V,v_cm_V,v_out_p_V,v_out_n_V,i_p_A,i_n_A,i_cm_A');
end

% ---------------------------------------------------------------------------------------------------------------
% 모형 부품.
function path = semiconductor_path(block)
path = ['ee_lib/Semiconductors &' newline 'Converters/' block];
end

function handles = ports(model, name)
handles = get_param([model '/' name], 'PortHandles');
end

function wire(model, first, second)
if ~isempty(first) && ~isempty(second), add_line(model, first, second); end
end

function model = new_model()
model = 'nuri_311y';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/S']);
wire(model, ports(model, 'S').RConn(1), ports(model, 'G').LConn(1));
end

function pairs = high_target(variable, value)
pairs = {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
end

function direct_voltage(model, name, voltage_V, positive, ground)
add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', [model '/' name], 'v0', num2str(voltage_V, 17));
wire(model, ports(model, name).LConn(1), positive);
wire(model, ports(model, name).RConn(1), ground);
end

function sine_source(model, name, amplitude_V, frequency_Hz, ground)
add_block('fl_lib/Electrical/Electrical Sources/AC Voltage Source', [model '/' name], ...
    'amp', num2str(amplitude_V, 17), 'frequency', num2str(frequency_Hz, 17));
wire(model, ports(model, name).RConn(1), ground);
end

% 꺾은선 표 [시각, 값]을 따르는 전압원 또는 전류원. 전류원은 positive 단자로 전류를 밀어 넣는다.
function driven_source(model, name, kind, table, positive, ground)
add_block('simulink/Sources/From Workspace', [model '/' name '_table'], 'VariableName', mat2str(table, 17), ...
    'SampleTime', '0', 'Interpolate', 'on', 'ZeroCross', 'on', 'OutputAfterFinalValue', 'Holding final value');
unit = 'V';
if strcmp(kind, 'Current'), unit = 'A'; end
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', unit);
add_block(['fl_lib/Electrical/Electrical Sources/Controlled ' kind ' Source'], [model '/' name]);
add_line(model, [name '_table/1'], [name '_ps/1']);
source = ports(model, name); % LConn = +, RConn = [신호, −]
wire(model, ports(model, [name '_ps']).RConn(1), source.RConn(1));
% 전류원은 신호가 양수이면 전류가 LConn(1)에서 나와 소자로 들어간다.
wire(model, source.LConn(1), positive);
wire(model, source.RConn(2), ground);
end

% 전압원에서 소자의 단자로 들어가는 전류. 원천의 기록 i는 원천 안에서 + → − 방향이라 부호를 바꾼다.
function current = into_positive(node)
current = -node.i.series.values('A');
end

function resistor(model, name, resistance_Ohm, first, second)
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/' name], 'R', num2str(resistance_Ohm, 17));
wire(model, ports(model, name).LConn(1), first);
wire(model, ports(model, name).RConn(1), second);
end

function star_load(model, phases, ground, load_Ohm)
for k = 1:3, resistor(model, sprintf('load%d', k), load_Ohm, phases(k), ground); end
end

% 정격 속도 원천 → 토크 센서 → 회전자 R. 케이스와 원천의 C는 기계 접지다.
function shaft(model, rotor, housing, speed_rad_s)
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/MG']);
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/drive']);
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/torque_sensor']);
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/speed'], ...
    'constant', num2str(speed_rad_s, 17), 'constant_unit', 'rad/s');
housing_ground = ports(model, 'MG').LConn(1);
wire(model, housing, housing_ground);
drive = ports(model, 'drive');
sensor = ports(model, 'torque_sensor');
[drive_shaft, drive_signal, drive_case] = deal(drive.LConn(1), drive.RConn(1), drive.RConn(2));
wire(model, ports(model, 'speed').RConn(1), drive_signal);
wire(model, drive_case, housing_ground);
wire(model, drive_shaft, sensor.LConn(1));
wire(model, sensor.RConn(1), rotor);
end

% 전압 센서 (접지 기준).
function probes(model, names, nodes, ground)
for k = 1:numel(names)
  sensor = ['probe_' names{k}];
  add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', [model '/' sensor]);
  handles = ports(model, sensor); % LConn = +, RConn = [신호, −]
  wire(model, handles.LConn(1), nodes(k));
  wire(model, handles.RConn(2), ground);
end
end

function log = run_model(model, stop_s, step_s, times, solver)
if nargin < 5, solver = 'ode23t'; end
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', solver, 'RelTol', '1e-8', 'AbsTol', '1e-10', ...
    'MaxStep', num2str(step_s, 17), 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', mat2str(times, 17), ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogLimitData', 'off', ...
    'SimscapeLogToSDI', 'off', 'ReturnWorkspaceOutputs', 'on');
result = sim(model, 'TimeOut', 900);
log = result.nuri_log;
end

% ---------------------------------------------------------------------------------------------------------------
% 풀이기가 멈춘 시각 가운데 정한 시각만 쓴다 (보간하지 않는다). 계단 시각에는 계단 뒤의 점을 쓴다.
function rows = sample_rows(recorded, times, name)
rows = zeros(numel(times), 1);
for k = 1:numel(times)
  distance = abs(recorded - times(k));
  rows(k) = find(distance <= min(distance), 1, 'last');
  if distance(rows(k)) > 1e-12 + 1e-12*abs(times(k)), error('%s: 시각 %g의 점이 없다.', name, times(k)); end
end
end

function write_samples(output_folder, name, data, times, header)
rows = sample_rows(data(:,1), times, name);
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_311y_' name '.csv']), 'w');
fprintf(file, '%s\n', header);
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data(rows, :)');
fclose(file);
fprintf('%s: %d점을 썼다 (풀이기 점 %d개, 끝 시각 %g).\n', name, numel(times), size(data, 1), data(end, 1));
end
