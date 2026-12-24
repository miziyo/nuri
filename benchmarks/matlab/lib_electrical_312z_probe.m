function records = lib_electrical_312z_probe(output_folder, selected, tolerance_factor)
%LIB_ELECTRICAL_312Z_PROBE 작업 312z: 평균값 변환기, 간이 발전기, HESM, 일반·피에조 액추에이터, 자기 블록을 밖에서 측정한다.
%
%   lib_electrical_312z_probe('../data')                  % 모든 사례
%   lib_electrical_312z_probe('../data', {'av_three'})    % 고른 사례만
%   lib_electrical_312z_probe(folder, {}, 10)             % 허용 오차를 10배로 (로컬 풀이기 사례는 간격을 2배로)
%
% 블록 원본은 열지 않는다. 파라미터 창, 단자 값, 공개된 simlog만 쓴다.
% 출력: simscape_lib_electrical_312z_<사례>.csv. 첫 열은 시간 t_s다. 식과 결론: docs/problems/312z-pc-probe.md
% 따로 적지 않은 값은 블록 기본값이다. 전기 연결은 모두 펼친 포트다. (L)은 후진 오일러 로컬 풀이기, 간격 10 us로 푼 사례다.
%
% av_ : Average-Value Voltage Source Converter. 직류 300 V, 직렬 0.1 Ohm, - 단자는 접지
%   av_three        3상, 변조파 0.8, 부하 5/10/10 Ohm + 10 mH (Y, 중성점은 10 kOhm으로 접지), 손실 고정 1 W
%   av_three_angle  3상, 주파수 고정, 크기 100 V, 각 0.3 rad, 같은 부하
%   av_three_loss   3상, 손실 계수 방식, av_three_profile은 손실 표 방식 (이 스크립트의 표)
%   av_three_step   3상, 변조파 0.8, 0.03 s에 상마다 10 Ohm을 더한다 (Y)
%   av_blocked      3상, 교류 전원 150 V 진폭, 0.02 s에 펄스를 막는다
%   av_rectifier    3상, 펄스 막힘, 직류 쪽 20 Ohm과 1 mF, krec 0.05 Ohm (L)
%   av_single       단상, 변조파 0.1 + 0.8 sin, 5 Ohm + 10 mH, b 단자 접지 (L)
%   av_single_step  단상, 변조 0.5 -> -0.7 (0.04 s), Idc0 5 A, Time0 0.03 s (L)
%   av_single_angle 단상, 크기 100 V, 각 0.3 rad
% gn_ : Simplified Generator. 축을 2 pi 30 rad/s로 돌린다. 전력 지령 0.5
%   gn_no_load, gn_load, gn_short   부하 10 kOhm / 0.1 s에 5 Ohm (Y) / 0.1 s에 세 상을 0.01 Ohm으로 단락
%   gn_shaft                        축 자유, 처음 속도 188.5 rad/s, 부하 5 Ohm, 외부 토크 100 N m
% hm_ : Hybrid Excitation PMSM. 중성점과 f-는 접지
%   hm_voltage   20 rad/s, 0.002 s에 상전압 50, -20, -40 V, 계자 10 V (0.010 s에 30 V)
%   hm_field     20 rad/s, 상 단자 단락, 0.002 s에 계자 0 -> 30 V
%   hm_free      축에 0.001 kg m^2, 상전압 계단
% ga_ : Generic Actuator (r 회전, l 직선)
%   ga_r_speed, ga_r_pwm, ga_l_speed   12 V, 속도를 훑는다 (평균 방식 / PWM 방식 / 직선, 평균 방식)
%   ga_r_table                         꺾인 토크 표 (이 스크립트의 표), 6 V, 속도를 훑는다
%   ga_r_voltage, ga_r_voltage_pwm     50 rad/s, 전압 -20 -> 20 V
%   ga_r_free                          축 자유, 12 V, 회전자 감쇠 1e-5
% pz_ : Piezo Actuator (r 회전, l 직선). 입력은 주파수, 전압 실효값
%   pz_l_speed, pz_r_speed             공진 주파수, 정격 전압, 속도를 훑는다
%   pz_l_frequency, pz_r_frequency     속도 고정, 주파수를 훑는다
%   pz_r_offset                        공진보다 500 Hz 높은 주파수, 속도를 훑는다
%   pz_l_voltage, pz_r_voltage         속도 고정, 전압을 음에서 양으로
%   pz_l_hold, pz_r_hold               전압 0, 속도를 훑는다 (정지 마찰)
%   pz_l_free, pz_r_free               축 자유, 0.01 s에 켜고 중간에 끈다
% mg_ : Rotating Air Gap과 Magnetic Rotor. 축을 2 pi rad/s로 돌린다
%   mg_gap0, mg_gap1000                기자력 0, 1000 A
%   mg_slot3                           치 번호 3
%   mg_other                           극쌍 4, 치 6, 다른 치수, 1000 A
%   mg_rotor                           Magnetic Rotor, 치마다 자기 저항 (기본값)을 단다
if nargin < 1, output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib'); load_system('nesl_utility');
T = simscape_record_tools();
cases = [converter_cases(T), generator_cases(T), motor_cases(T), generic_cases(T), piezo_cases(T), magnetic_cases(T)];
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
% tolerance가 'local'이면 로컬 풀이기를 쓴다
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'columns', {columns}, 'tolerance', tolerance);
end

function parameters = expanded(), parameters = {'port_option', 'ee.enum.threePhasePort.expanded'}; end

function block = ramp(name, node, first, last, duration_s)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str((last - first)/duration_s, 17), 'initial_output', num2str(first, 17)}, {'R1', node}};
end

function blocks = vector_sine(T, node, amplitude)
% 1x3 신호: amplitude·sin(2 pi 60 t - k·120도)
shift = [0 -1 1]*2*pi/3;
blocks = {};
for k = 1:3
  pick = zeros(1, 3); pick(k) = 1;
  blocks = [blocks; {T.sine_signal(sprintf('Wave%d', k), sprintf('%sw%d', node, k), amplitude, 0, 60, shift(k))
                     {sprintf('Pick%d', k), 'fl_lib/Physical Signals/Functions/PS Gain', {'gain', mat2str(pick)}, {'L1', sprintf('%sw%d', node, k), 'R1', sprintf('%sg%d', node, k)}}}]; %#ok<AGROW>
end
blocks = [blocks; {{'Join1', 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', [node 'g1'], 'L2', [node 'g2'], 'R1', [node 'j']}}
                   {'Join2', 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', [node 'j'], 'L2', [node 'g3'], 'R1', node}}}];
end

function blocks = star(T, prefix, ohm, henry, center)
blocks = {};
phase = 'abc';
for k = 1:3
  if henry > 0
    middle = [prefix phase(k)];
    blocks = [blocks; {T.resistor([prefix 'R' phase(k)], phase(k), middle, ohm(k)); T.inductor([prefix 'L' phase(k)], middle, center, henry, 0)}]; %#ok<AGROW>
  else
    blocks = [blocks; {T.resistor([prefix 'R' phase(k)], phase(k), center, ohm(k))}]; %#ok<AGROW>
  end
end
end

function blocks = switched_star(T, prefix, ohm, time_s, center)
blocks = {T.step_signal([prefix 'Close'], [prefix 'on'], time_s, 0, 1)};
phase = 'abc';
for k = 1:3
  middle = [prefix phase(k)];
  blocks = [blocks; {T.resistor([prefix 'R' phase(k)], phase(k), middle, ohm)
                     {[prefix 'S' phase(k)], 'fl_lib/Electrical/Electrical Elements/Switch', {'R_closed', '1e-3', 'G_open', '1e-8', 'Threshold', '0.5'}, {'L1', middle, 'R1', [prefix 'on'], 'R2', center}}}]; %#ok<AGROW>
end
end

% ---------- Average-Value Voltage Source Converter ----------
function cases = converter_cases(T)
three = 'ee_lib/Semiconductors &~Converters/Converters/Average-Value~Voltage Source~Converter~(Three-Phase)';
single = 'ee_lib/Semiconductors &~Converters/Converters/Average-Value~Voltage Source~Converter';
root = 'ee.enum.converters.';
angle_mode = {'frequency_option', [root 'frequency.constant'], 'input_option', [root 'inputOption.MagAngle']};
losses = @(name) {'losses_parameterization', [root 'losses.' name]};
ac_ports = {'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'ground'};
wave_device = @(parameters) {{'Device', three, [expanded() parameters], [{'L1', 'wave'} ac_ports]}};
angle_ports = {'L1', 'size', 'L2', 'angle', 'L3', 'a', 'L4', 'b', 'L5', 'c', 'R1', 'p', 'R2', 'ground'};
enable_ports = [{'L1', 'wave', 'L5', 'enable'} ac_ports];
battery = {T.dc_voltage('Battery', 'supply', 300); T.resistor('BatteryR', 'supply', 'p', 0.1)};
load_y = [star(T, 'x', [5 10 10], 10e-3, 'star'); {T.resistor('StarR', 'star', 'ground', 1e4)}];
wave = vector_sine(T, 'wave', 0.8);
grid = {};
phase = 'abc'; shift = [0 -1 1]*2*pi/3;
for k = 1:3
  p = phase(k);
  grid = [grid; {T.sine_signal(['Grid' p], ['grid' p], 150, 0, 60, 0.3 + shift(k)); T.voltage_source(['GridV' p], ['grid' p], ['e' p])
                 T.resistor(['LineR' p], p, ['y' p], 0.5); T.inductor(['LineL' p], ['y' p], ['e' p], 2e-3, 0)}]; %#ok<AGROW>
end
columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'I', 'i_into_ac', 'A'; 'p.v', 'vdc_V', 'V'; 'idc', 'idc_A', 'A'; 'powerDissipated', 'loss_W', 'W'};
single_columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'iac', 'iac_A', 'A'; 'p.v', 'vdc_V', 'V'; 'idc', 'idc_A', 'A'};
one = @(parameters, ports) {{'Device', single, parameters, [ports {'R1', 'p', 'R2', 'ground'}]}};
branch = @(last) {T.resistor('LoadR', 'a', 'x', 5); T.inductor('LoadL', 'x', last, 10e-3, 0)};
zero_wave = {{'Zero', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', '[0 0 0]'}, {'R1', 'wave'}}};
cases = {
  make_spec('av_three', [wave_device({}); wave; load_y; battery], 0.05, 1000, columns, 1e-7)
  make_spec('av_three_angle', [{{'Device', three, [expanded() angle_mode], angle_ports}}; {T.constant_signal('Size', 'size', 100); T.constant_signal('Angle', 'angle', 0.3)}; load_y; battery], 0.05, 1000, columns, 1e-7)
  make_spec('av_three_loss', [wave_device(losses('coefficients')); wave; load_y; battery], 0.05, 1000, columns, 1e-7)
  make_spec('av_three_profile', [wave_device([losses('profile') {'Ploss_vect', '[28 38 61 77 108]', 'Irms_vect', '[5 7 10 12 15]'}]); wave; load_y; battery], 0.05, 1000, columns, 1e-7)
  make_spec('av_three_step', [wave_device({}); wave; load_y; switched_star(T, 's', 10, 0.03, 'star'); battery], 0.06, 1200, columns, 1e-7)
  make_spec('av_blocked', [{{'Device', three, [expanded() {'enable_block_pulses_input', 'true'}], enable_ports}; T.step_signal('Enable', 'enable', 0.02, 1, 0)}; wave; grid; battery], 0.04, 1000, columns, 1e-6)
  make_spec('av_rectifier', [{{'Device', three, [expanded() {'enable_block_pulses_input', 'true', 'krec', '0.05'}], enable_ports}; T.constant_signal('Enable', 'enable', 0)}; zero_wave; grid
      {T.resistor('LoadR', 'p', 'ground', 20); T.capacitor('LoadC', 'p', 'ground', 1e-3, 1)}], 0.1, 1000, columns, 'local')
  make_spec('av_single', [one({}, {'L1', 'wave', 'L2', 'a', 'L3', 'ground'}); {T.sine_signal('Wave', 'wave', 0.8, 0.1, 60, 0)}; branch('ground'); battery], 0.06, 1200, single_columns, 'local')
  make_spec('av_single_step', [one({'Idc0', '5', 'Time0', '0.03'}, {'L1', 'wave', 'L2', 'a', 'L3', 'ground'}); {T.step_signal('Wave', 'wave', 0.04, 0.5, -0.7)}; branch('ground'); battery], 0.08, 1600, single_columns, 'local')
  make_spec('av_single_angle', [one({'input_option', [root 'inputOption.MagAngle']}, {'L1', 'size', 'L2', 'angle', 'L3', 'a', 'L4', 'b'}); {T.constant_signal('Size', 'size', 100); T.constant_signal('Angle', 'angle', 0.3); T.resistor('BR', 'b', 'ground', 1e4)}; branch('b'); battery], 0.06, 1200, single_columns, 1e-6)}';
end

% ---------- Simplified Generator ----------
function cases = generator_cases(T)
source = 'ee_lib/Electromechanical/Simplified Generator';
ports = {'L1', 'shaft', 'L2', 'rground', 'L3', 'order', 'R1', 'a', 'R2', 'b', 'R3', 'c', 'R4', 'ground'};
frame = {'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}};
order = T.constant_signal('Order', 'order', 0.5);
drive = {{'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}; T.constant_signal('Speed', 'speed', 60*pi)};
columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'IL', 'i_out', 'A'; 'Vinternal', 'e_inner', 'V'; 'w', 'shaft_rad_per_s', 'rad/s'; 't', 'shaft_torque_Nm', 'N*m'
           'electrical_torque', 'electric_torque_Nm', 'N*m'; 'activeElectricalPower', 'filtered_power_W', 'W'; 'mechanicalPowerPU', 'mechanical_power_pu', '1'; 'omegaDel', 'speed_change_pu', '1'; 'theta', 'angle_rad', 'rad'};
device = @(parameters) {{'Device', source, [expanded() parameters], ports}; frame; order};
base = [star(T, 'x', [1e4 1e4 1e4], 0, 'star'); {T.resistor('StarR', 'star', 'ground', 1e3)}];
push = {{'Push', 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', {}, {'L1', 'rground', 'R1', 'push', 'R2', 'shaft'}}; T.constant_signal('PushValue', 'push', 100)};
cases = {
  make_spec('gn_no_load', [device({}); drive; base], 0.1, 1000, columns, 1e-7)
  make_spec('gn_load', [device({}); drive; base; switched_star(T, 's', 5, 0.1, 'star')], 0.25, 2500, columns, 1e-7)
  make_spec('gn_short', [device({}); drive; base; switched_star(T, 's', 0.01, 0.1, 'star')], 0.25, 2500, columns, 1e-7)
  make_spec('gn_shaft', [device({'w', '188.5', 'w_specify', 'on', 'w_priority', 'High'}); push; star(T, 'x', [5 5 5], 0, 'star'); {T.resistor('StarR', 'star', 'ground', 1e3)}], 0.2, 2000, columns, 1e-7)}';
end

% ---------- Hybrid Excitation PMSM ----------
function cases = motor_cases(T)
source = 'ee_lib/Electromechanical/Permanent Magnet/Hybrid Excitation~PMSM';
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'ground', 'R1', 'f', 'R2', 'ground', 'R3', 'shaft', 'R4', 'rground'};
base = {{'Device', source, expanded(), ports}; {'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}};
drive = {{'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}; T.constant_signal('Speed', 'speed', 20)};
phases = @(volt) {T.step_signal('SignalA', 'sa', 2e-3, 0, volt(1)); T.voltage_source('SourceA', 'sa', 'a'); T.step_signal('SignalB', 'sb', 2e-3, 0, volt(2)); T.voltage_source('SourceB', 'sb', 'b')
                  T.step_signal('SignalC', 'sc', 2e-3, 0, volt(3)); T.voltage_source('SourceC', 'sc', 'c')};
field = @(time_s, before, after) {T.step_signal('SignalF', 'sf', time_s, before, after); T.voltage_source('SourceF', 'sf', 'f')};
columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'fd_p.v', 'vf_V', 'V'; 'i_a', 'ia_A', 'A'; 'i_b', 'ib_A', 'A'; 'i_c', 'ic_A', 'A'; 'i_d', 'id_A', 'A'; 'i_q', 'iq_A', 'A'; 'i_0', 'i0_A', 'A'; 'i_f', 'if_A', 'A'
           'electrical_torque', 'electric_torque_Nm', 'N*m'; 'angular_position', 'angle_deg', 'deg'; 'angular_velocity', 'speed_rad_per_s', 'rad/s'};
cases = {
  make_spec('hm_voltage', [base; drive; phases([50 -20 -40]); field(0.010, 10, 30)], 0.03, 1500, columns, 1e-8)
  make_spec('hm_field', [base; drive; phases([0 0 0]); field(0.002, 0, 30)], 0.1, 2000, columns, 1e-8)
  make_spec('hm_free', [base; {{'Load', 'fl_lib/Mechanical/Rotational Elements/Inertia', {'inertia', '0.001'}, {'L1', 'shaft'}}}; phases([50 -20 -40]); field(0.010, 10, 30)], 0.05, 1500, columns, 1e-8)}';
end

% ---------- Generic Actuator ----------
function cases = generic_cases(T)
rotary = 'ee_lib/Electromechanical/Mechatronic~Actuators/Generic Rotary~Actuator';
linear = 'ee_lib/Electromechanical/Mechatronic~Actuators/Generic Linear~Actuator';
average = {'pwm_or_av', 'ee.enum.pwm_or_av.averaged'};
r_ports = {'L1', 'p', 'L2', 'shaft', 'R1', 'ground', 'R2', 'rground'};
l_ports = {'L1', 'p', 'L2', 'shaft', 'R1', 'ground', 'R2', 'tground'};
r_frame = {'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}};
l_frame = {'Frame', 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', {}, {'L1', 'tground'}};
r_drive = {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}};
l_drive = {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'tground'}};
r_columns = {'v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'w', 'speed_rad_per_s', 'rad/s'; 'torque_electrical', 'electric_torque_Nm', 'N*m'; 't', 'port_torque_Nm', 'N*m'};
l_columns = {'v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'velocity', 'speed_m_per_s', 'm/s'; 'force_electrical', 'electric_force_N', 'N'; 'f', 'port_force_N', 'N'};
rated = {T.dc_voltage('Supply', 'p', 12)};
sweep = {ramp('Volt', 'volt', -20, 20, 1); T.voltage_source('Supply', 'volt', 'p'); T.constant_signal('Speed', 'speed', 50)};
cases = {
  make_spec('ga_r_speed', [{{'Device', rotary, average, r_ports}; r_frame; r_drive; ramp('Speed', 'speed', -250, 350, 1)}; rated], 1, 1000, r_columns, 1e-7)
  make_spec('ga_r_pwm', [{{'Device', rotary, {}, r_ports}; r_frame; r_drive; ramp('Speed', 'speed', -250, 350, 1)}; rated], 1, 1000, r_columns, 1e-7)
  make_spec('ga_r_table', [{{'Device', rotary, [average {'w_vec', '[-1000 0 1000 2000 3000]', 'T_vec', '[.05 .04 .025 .012 -.004]'}], r_ports}; r_frame; r_drive; ramp('Speed', 'speed', -250, 350, 1)}; {T.dc_voltage('Supply', 'p', 6)}], 1, 1000, r_columns, 1e-7)
  make_spec('ga_l_speed', [{{'Device', linear, average, l_ports}; l_frame; l_drive; ramp('Speed', 'speed', -20, 40, 1)}; rated], 1, 1000, l_columns, 1e-7)
  make_spec('ga_r_voltage', [{{'Device', rotary, average, r_ports}; r_frame; r_drive}; sweep], 1, 999, r_columns, 1e-7)
  make_spec('ga_r_voltage_pwm', [{{'Device', rotary, {}, r_ports}; r_frame; r_drive}; sweep], 1, 999, r_columns, 1e-7)
  make_spec('ga_r_free', [{{'Device', rotary, [average {'lam', '1e-5'}], r_ports}; r_frame}; rated], 4, 1000, r_columns, 1e-8)}';
end

% ---------- Piezo Actuator ----------
function cases = piezo_cases(T)
rotary = 'ee_lib/Electromechanical/Mechatronic~Actuators/Piezo Rotary~Actuator';
linear = 'ee_lib/Electromechanical/Mechatronic~Actuators/Piezo Linear~Actuator';
r_frame = {'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}};
l_frame = {'Frame', 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', {}, {'L1', 'tground'}};
r_base = {{'Device', rotary, {}, {'L1', 'frequency', 'L2', 'volt', 'L3', 'shaft', 'R1', 'o1', 'R2', 'o2', 'R3', 'rground'}}; r_frame};
l_base = {{'Device', linear, {}, {'L1', 'frequency', 'L2', 'volt', 'L3', 'shaft', 'R1', 'o1', 'R2', 'o2', 'R3', 'tground'}}; l_frame};
r_drive = {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}};
l_drive = {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'tground'}};
r_columns = {'f', 'frequency_Hz', 'Hz'; 'v', 'v_rms_V', 'V'; 'i_out', 'i_rms_A', 'A'; 'angular_velocity', 'speed_rad_per_s', 'rad/s'; 'torque', 'torque_into_block_Nm', 'N*m'};
l_columns = {'f', 'frequency_Hz', 'Hz'; 'v', 'v_rms_V', 'V'; 'i_out', 'i_rms_A', 'A'; 'velocity', 'speed_m_per_s', 'm/s'; 'force', 'force_into_block_N', 'N'};
fixed = @(name, node, value) T.constant_signal(name, node, value);
r_case = @(name, hertz, volt, speed) make_spec(name, [r_base; {r_drive; ramp('Hertz', 'frequency', hertz(1), hertz(2), 1); ramp('Volt', 'volt', volt(1), volt(2), 1); ramp('Speed', 'speed', speed(1), speed(2), 1)}], 1, 999, r_columns, 1e-7);
l_case = @(name, hertz, volt, speed) make_spec(name, [l_base; {l_drive; ramp('Hertz', 'frequency', hertz(1), hertz(2), 1); ramp('Volt', 'volt', volt(1), volt(2), 1); ramp('Speed', 'speed', speed(1), speed(2), 1)}], 1, 999, l_columns, 1e-7);
on_off = @(level, off_s) {T.step_signal('On', 'on', 0.01, 0, level); T.step_signal('Off', 'off', off_s, 0, -level); {'Sum', 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', 'on', 'L2', 'off', 'R1', 'volt'}}};
cases = {
  l_case('pz_l_speed', [92e3 92e3], [5.7 5.7], [-.1 .3])
  l_case('pz_l_frequency', [85e3 100e3], [5.7 5.7], [.02 .02])
  l_case('pz_l_voltage', [92e3 92e3], [-8 8], [.02 .02])
  l_case('pz_l_hold', [92e3 92e3], [0 0], [-.05 .05])
  make_spec('pz_l_free', [l_base; {fixed('Hertz', 'frequency', 92e3)}; on_off(5.7, .02)], .03, 3000, l_columns, 1e-7)
  r_case('pz_r_speed', [40e3 40e3], [130 130], [-10 30])
  r_case('pz_r_offset', [40.5e3 40.5e3], [130 130], [-10 30])
  r_case('pz_r_frequency', [38e3 42e3], [130 130], [5 5])
  r_case('pz_r_voltage', [40e3 40e3], [-130 130], [5 5])
  r_case('pz_r_hold', [40e3 40e3], [0 0], [-1 1])
  make_spec('pz_r_free', [r_base; {fixed('Hertz', 'frequency', 40e3)}; on_off(130, .06)], .1, 2000, r_columns, 1e-7)}';
end

% ---------- Rotating Air Gap, Magnetic Rotor ----------
function cases = magnetic_cases(T)
gap = 'ee_lib/Electromechanical/Rotating Air Gap';
rotor = 'ee_lib/Electromechanical/Magnetic Rotor';
frame = {{'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'case'}}
         {'MagneticFrame', 'fl_lib/Magnetic/Magnetic Elements/Magnetic Reference', {}, {'L1', 'mground'}}
         {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'case'}}; T.constant_signal('Speed', 'speed', 2*pi)};
source = @(ampere) {{'Mmf', 'fl_lib/Magnetic/Magnetic Sources/Controlled MMF Source', {}, {'L1', 'north', 'R1', 'ampere', 'R2', 'mground'}}; T.constant_signal('Ampere', 'ampere', ampere)};
columns = {'mmf', 'mmf_A', 'A'; 'phi', 'flux_Wb', 'Wb'; 't', 'torque_Nm', 'N*m'; 'rotorAngle', 'angle_deg', 'deg'};
one = @(name, parameters, ampere) make_spec(name, [{{'Device', gap, parameters, {'L1', 'case', 'L2', 'shaft', 'L3', 'north', 'R1', 'mground'}}}; frame; source(ampere)], 1, 1000, columns, 1e-7);
join = {'North', 'nesl_utility/Array Connection', {'Domain', 'foundation.magnetic.magnetic', 'NumScalarElements', '9'}, {'R1', 'northarray'}};
south = {'South', 'nesl_utility/Array Connection', {'Domain', 'foundation.magnetic.magnetic', 'NumScalarElements', '9'}, {'R1', 'southarray'}};
teeth = {}; rotor_columns = {};
for k = 1:9
  join{4} = [join{4}, {sprintf('L%d', k), sprintf('tooth%d', k)}];
  south{4} = [south{4}, {sprintf('L%d', k), 'mground'}];
  teeth = [teeth; {{sprintf('Tooth%d', k), 'fl_lib/Magnetic/Magnetic Elements/Reluctance', {}, {'L1', sprintf('tooth%d', k), 'R1', 'mground'}}}]; %#ok<AGROW>
  rotor_columns = [rotor_columns; {sprintf('AirGaps#%d.mmf', k), sprintf('mmf%d_A', k), 'A'; sprintf('AirGaps#%d.phi', k), sprintf('flux%d_Wb', k), 'Wb'; sprintf('AirGaps#%d.t', k), sprintf('torque%d_Nm', k), 'N*m'}]; %#ok<AGROW>
end
cases = {
  one('mg_gap0', {}, 0)
  one('mg_gap1000', {}, 1000)
  one('mg_slot3', {'slot', '3'}, 1000)
  one('mg_other', {'Nr', '4', 'Ns', '6', 'g', '2', 'lm', '4', 'r', '50', 'l', '30', 'mur', '1.2', 'B0', '.5'}, 1000)
  make_spec('mg_rotor', [{{'Device', rotor, {}, {'L1', 'case', 'L2', 'shaft', 'L3', 'northarray', 'R1', 'southarray'}}}; frame; {join; south}; teeth], 1, 500, [rotor_columns; {'AirGaps#1.rotorAngle', 'angle_deg', 'deg'}], 1e-7)}';
end

% ---------- 실행과 저장 ----------
function data = record(T, spec, output_folder, factor)
model = T.model('k312z_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
% 평균값 변환기의 단상은 한 주기 평균에 지연 연산을 쓴다. 지연 기록의 메모리 한도 [kB]를 올린다.
set_param([model '/Solver'], 'DelaysMemoryBudget', '1000000');
if ischar(spec.tolerance)
  step_s = 1e-5; if factor > 1, step_s = 2e-5; end
  set_param([model '/Solver'], 'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_BACKWARD_EULER_ADVANCER', 'LocalSolverSampleTime', num2str(step_s), 'DoFixedCost', 'off');
  tolerance = 1e-6;
else
  tolerance = spec.tolerance*factor;
end
set_param(model, 'RelTol', num2str(tolerance, 17), 'AbsTol', num2str(tolerance/100, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 60);
if numel(result.tout) ~= spec.steps + 1, error('제한 시간 안에 끝나지 않았다 (%d점).', numel(result.tout)); end
data = result.tout(:);
names = {'t_s'};
for k = 1:size(spec.columns, 1)
  node = result.simlog.Device;
  for part = strsplit(spec.columns{k, 1}, '.')
    pieces = strsplit(part{1}, '#');
    node = node.(pieces{1});
    if numel(pieces) > 1, node = node(str2double(pieces{2})); end
  end
  values = node.series.values(spec.columns{k, 3});
  time_s = node.series.time;
  if numel(time_s) ~= numel(result.tout)
    % 로컬 풀이기는 모든 간격을 기록한다. 출력 시각과 가장 가까운 점을 고른다.
    index = interp1(time_s, 1:numel(time_s), result.tout, 'nearest', 'extrap');
    values = values(index, :);
  end
  data = [data, values]; %#ok<AGROW>
  label = spec.columns{k, 2};
  if size(values, 2) == 1, names = [names, label]; continue; end %#ok<AGROW>
  for phase = 'abc', names = [names, sprintf('%s_%s_%s', label, phase, spec.columns{k, 3})]; end %#ok<AGROW>
end
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312z_' spec.name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('== %s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
