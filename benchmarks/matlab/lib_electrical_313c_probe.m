function records = lib_electrical_313c_probe(output_folder, selected, tolerance_factor)
%LIB_ELECTRICAL_313C_PROBE 작업 313c: FEM 표 기계, Motor & Drive (System Level), Environment Parameters를 밖에서 측정한다.
%
%   lib_electrical_313c_probe('../data')                  % 모든 사례
%   lib_electrical_313c_probe('../data', {'fp_dq'})       % 고른 사례만
%   lib_electrical_313c_probe(folder, {}, 10)             % 허용 오차를 10배로 (로컬 풀이기 사례는 간격을 2배로)
%
% 블록 원본은 열지 않는다. 파라미터 창, 단자 값, 공개된 simlog만 쓴다. 표는 모두 이 파일에서 만든 값이다.
% 출력: simscape_lib_electrical_313c_<사례>.csv. 첫 열은 시간 t_s다. 식과 결론: docs/problems/313c-pc-probe.md
% 따로 적지 않은 값은 블록 기본값이다. (L)은 후진 오일러 로컬 풀이기, 간격 10 us로 풀고 모든 간격을 기록한 사례다.
%
% 표 (machine_tables): 극쌍 4, 기계각 주기 90도, d, q는 [A], th는 전기각이다.
%   Fd = 0.1 + 0.03 d - 0.0012 d^2 - 0.0005 q^2 + 0.004 cos(th) (1 + 0.1 d)
%   Fq = 0.04 q - 0.001 q^2 + 0.0006 d q + 0.003 sin(th + 20도)
%   T  = 0.6 q + 0.05 d q + 0.1 sin(th + 10도),  A상 자속 = Fd cos(th) - Fq sin(th)
%   동기기: Fd = 0.03 d - 0.0012 d|d| + (0.05 k - 0.003 k^2)(1 - 0.02 d) + (0.004 + 0.001 k^1.5) cos(th + 15도)(1 + 0.1 d), k는 계자 전류
%           Fq = 0.04 q - 0.001 q|q| - 0.001 k q + 0.003 sin(th + 20도), T = 0.6 q + 0.05 d q + 0.2 k q + 0.1 sin(th + 10도)
%
% fa_ : FEM-Parameterized Linear (l), Rotary (r) Actuator
%   fa_l_position, fa_l_current   미분 표 방식. 0.3 A에서 위치를 훑음 / 0.3 mm에서 전류를 -0.5 -> 1.5 A
%   fa_l_smooth                   같은 위치 훑기, smooth 보간
%   fa_l_calculated, fa_l_flux    힘을 블록이 계산, 미분 표 방식 / 자속 표 방식
%   fa_l_free                     12 V 계단, 용수철 400 N/m, 끝 멈춤 0.2 mm, 자화 저항 200 Ohm
%   fa_r_cyclic, fa_r_smooth      주기 180도, 0.3 A, -60 -> 540도
% fp_ : FEM-Parameterized PMSM. 세 상을 전류원으로 구동한다 (중성점 접지). 축은 2 pi rad/s
%   fp_2d, fp_2d_table            상호 인덕턴스 상수, 토크 계산 / 토크 표
%   fp_2d_loss                    같은 방식에 경험식 철손, 20 rad/s
%   fp_2d_sine                    정현파 역기전력 (Ld, Lq, PM 표), 전압 구동
%   fp_3d, fp_4d                  미분 표 (id, iq, 각) / (ia, ib, ic, 각)
%   fp_dq, fp_dq_polar, fp_a, fp_a_polar   자속 표 네 형식. 전류는 표 범위를 벗어난다
%   fp_dq_park                    d축이 앞서고 A상이 q축에 맞는 규칙
%   fp_dq_smooth                  smooth 보간
%   fp_dq_loss, fp_dq_loss_speed  철손 계수 표 (30 rad/s) / 속도별 철손 표 (100 rad/s)
% fs_ : FEM-Parameterized Synchronous Machine. 전류원 구동 (계자 포함)
%   fs_stator, fs_field, fs_loss  고정자 전류 변화 / 계자 전류 -1 -> 7 A / 철손 계수 표, -40 rad/s
% fi_ : FEM-Parameterized Induction Machine (L). 110 V (선간 실효), 50 Hz, 극쌍 2, 처음 i_d 1 A
%   fi_squirrel, fi_frequency, fi_smooth   130 rad/s / 회전자 저항을 주파수 표로 / smooth 보간
%   fi_free                       축 자유, 관성 0.02 kg m^2
%   fi_wound                      권선형, 회전자에 상마다 2 Ohm
% md_ : Motor & Drive (System Level). 24 V
%   md_step                       100 rad/s, 0.02 s에 토크 지령 0 -> 0.05 N m
%   md_speed, md_power            한계보다 큰 지령, 속도 -900 -> 900 rad/s, 한계는 표 / 토크와 전력
%   md_loss, md_loss_torque, md_efficiency   손실 표를 속도로 / 토크로 훑음, 효율 표를 속도로 훑음
%   md_envelope                   한계 표 (속도, 전압)
%   md_overtorque                 간헐 과토크 0.05 s, 회복 0.12 s, 지령 0.2 sin(2 pi 4 t)
%   md_switch, md_free            0.1 s에 공급 스위치 신호 1 -> 0 / 축 자유
% en_ : SPICE 소자와 Environment Parameters. 전압 -5 -> 0.7 V (NMOS는 -0.4 -> 5.6 V)
%   en_diode, en_diode_hot, en_diode_gmin    환경 블록 없음 / 350 K / GMIN 1e-6 S
%   en_nmos, en_nmos_hot, en_resistor_hot    환경 블록 없음 / 350 K, GMIN 1e-6 S / 350 K
if nargin < 1, output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [actuator_cases(T), pmsm_cases(T), synchronous_cases(T), induction_cases(T), drive_cases(T), environment_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  try
    records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
  catch problem
    fprintf('!! %s: %s\n', spec.name, problem.message);
    for q = 1:numel(problem.cause), fprintf('   %s\n', problem.cause{q}.message); end
  end
end
end

function spec = make_spec(name, blocks, stop_s, steps, columns, tolerance)
% tolerance가 'local'이면 로컬 풀이기를 쓴다
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'columns', {columns}, 'tolerance', tolerance);
end

function text = table_text(values)
text = sprintf('reshape(%s,%s)', mat2str(values(:)', 10), mat2str(size(values)));
end

function block = ramp(name, node, first, last, duration_s)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str((last - first)/duration_s, 17), 'initial_output', num2str(first, 17)}, {'R1', node}};
end

function blocks = turn(T, speed)
blocks = {{'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}
          {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}; T.constant_signal('Speed', 'speed', speed)};
end

function blocks = phase_currents(T, first, last)
blocks = {};
for k = 1:3
  p = char('a' + k - 1);
  blocks = [blocks; {T.current_source(['Source' p], ['i' p], p); ramp(['Ramp' p], ['i' p], first(k), last(k), 1)}]; %#ok<AGROW>
end
end

% ---------- FEM-Parameterized Linear, Rotary Actuator ----------
function cases = actuator_cases(T)
linear = 'ee_lib/Electromechanical/Mechatronic~Actuators/FEM-Parameterized~Linear Actuator';
rotary = 'ee_lib/Electromechanical/Mechatronic~Actuators/FEM-Parameterized~Rotary Actuator';
smooth = {'interp_method', 'simscape.enum.interpolation.smooth'};
place = @(value, unit) {'x', num2str(value), 'x_specify', 'on', 'x_priority', 'High', 'x_unit', unit};
l_tables = {'iVec', '[0 .4 1]', 'xVec', '[0 .5 1 2]', 'dfluxdiMatrix', '[.10 .08 .07 .06;.09 .075 .06 .05;.05 .045 .04 .03]', ...
    'dfluxdxMatrix', '[0 0 0 0;-20 -14 -9 -5;-40 -30 -22 -10]', 'ForceMatrix', '[0 0 0 0;-3 -2 -1.5 -1;-9 -7 -4 -2]', 'FluxMatrix', '[0 0 0 0;.038 .031 .026 .022;.080 .067 .056 .046]'};
r_tables = {'iVec', '[0 .4 1]', 'xVec', '[0 40 90 180]', 'dfluxdiMatrix', '[.10 .08 .06 .10;.09 .075 .05 .09;.05 .045 .03 .05]', ...
    'dfluxdxMatrix', '[0 0 0 0;.02 -.05 .03 .02;.06 -.11 .07 .06]', 'TorqueMatrix', '[0 0 0 0;5 -9 4 5;20 -35 15 20]'};
flux_mode = {'src_type', 'ee.enum.electromech.femLinearActuator.sourceType.voltage'};
calculated = {'calculate_force_matrix', 'ee.enum.enable.yes'};
l_ports = {'L1', 'p', 'L2', 'shaft', 'R1', 'ground', 'R2', 'tground'};
l_frame = {'Frame', 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', {}, {'L1', 'tground'}};
l_drive = {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'tground'}};
wide = {'Xmin', '-10', 'Xmax', '10', 'lam', '0', 'Mass', '1e-6'};
l_columns = {'p.v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'x', 'position_mm', 'mm'; 'vel', 'speed_m_per_s', 'm/s'; 'magnetic_force', 'magnetic_force_N', 'N'};
flux_columns = [l_columns; {'flux', 'flux_Wb', 'Wb'}];
r_columns = {'p.v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'x', 'position_deg', 'deg'; 'w', 'speed_rad_per_s', 'rad/s'; 'magnetic_torque', 'magnetic_torque_Nm', 'N*m'};
constant_current = {{'Source', 'fl_lib/Electrical/Electrical Sources/DC Current Source', {'i0', '.3'}, {'L1', 'p', 'R1', 'ground'}}};
slide = @(name, parameters, columns) make_spec(name, [{{'Device', linear, [l_tables wide place(-.3, 'mm') parameters], l_ports}; l_frame; l_drive; T.constant_signal('Speed', 'speed', .0028)}; constant_current], 1, 1000, columns, 1e-7);
rotate = @(name, parameters) make_spec(name, [{{'Device', rotary, [r_tables {'lam', '0', 'Inertia', '1e-9'} place(-60, 'deg') parameters], {'L1', 'p', 'L2', 'shaft', 'R1', 'ground', 'R2', 'rground'}}}; turn(T, 10*pi/3); constant_current], 1, 1200, r_columns, 1e-7);
cases = {
  slide('fa_l_position', {}, l_columns)
  make_spec('fa_l_current', {{'Device', linear, [l_tables wide place(.3, 'mm')], l_ports}; l_frame; l_drive; T.constant_signal('Speed', 'speed', 0); T.current_source('Source', 'order', 'p'); ramp('Order', 'order', -.5, 1.5, 1)}, 1, 1000, l_columns, 1e-7)
  slide('fa_l_smooth', smooth, l_columns)
  slide('fa_l_calculated', calculated, l_columns)
  slide('fa_l_flux', [flux_mode calculated], flux_columns)
  make_spec('fa_l_free', {{'Device', linear, [l_tables place(1.5, 'mm') {'Xmin', '.2', 'Xmax', '2', 'K_endstop', '1e5', 'D_endstop', '50', 'Rm', '200'}], l_ports}; l_frame
      {'Spring', 'fl_lib/Mechanical/Translational Elements/Translational Spring', {'spr_rate', '400'}, {'L1', 'shaft', 'R1', 'tground'}}; T.voltage_source('Source', 'order', 'p'); T.step_signal('Order', 'order', 1e-3, 0, 12)}, .08, 1600, l_columns, 1e-8)
  rotate('fa_r_cyclic', {})
  rotate('fa_r_smooth', smooth)}';
end

% ---------- FEM-Parameterized PMSM ----------
function M = machine_tables()
M.id = [-6 -2 0 2 6]; M.iq = [-6 -3 0 3 6]; M.x = 0:15:90; M.I = [0 2 6]; M.B = [-180 -90 0 90 180];
fd = @(d, q, th) .1 + .03*d - .0012*d.^2 - .0005*q.^2 + .004*cosd(th).*(1 + .1*d);
fq = @(d, q, th) .04*q - .001*q.^2 + .0006*d.*q + .003*sind(th + 20);
tq = @(d, q, th) .6*q + .05*d.*q + .1*sind(th + 10);
[d, q, x] = ndgrid(M.id, M.iq, M.x);
M.Fd = fd(d, q, 4*x); M.Fq = fq(d, q, 4*x); M.T = tq(d, q, 4*x); M.Fa = M.Fd.*cosd(4*x) - M.Fq.*sind(4*x);
[i, b, x] = ndgrid(M.I, M.B, M.x);
d = -i.*sind(b); q = i.*cosd(b);
M.Pd = fd(d, q, 4*x); M.Pq = fq(d, q, 4*x); M.PT = tq(d, q, 4*x); M.Pa = M.Pd.*cosd(4*x) - M.Pq.*sind(4*x);
end

function cases = pmsm_cases(T)
source = 'ee_lib/Electromechanical/Permanent Magnet/FEM-Parameterized~PMSM';
file = 'ee.electromech.pmsm.fem_motor.';
root = 'ee.enum.fem_motor.';
smooth = {'interp_method', 'simscape.enum.interpolation.smooth'};
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'ground', 'R1', 'shaft', 'R2', 'rground'};
common = {'Rs', '.5', 'Inertia', '1e-6', 'angular_position', '0', 'angular_position_specify', 'on', 'angular_position_priority', 'High'};
flat = [common {'N', '4', 'iVec', '[-2 0 1 3]', 'xVec', '[0 20 50 90]', 'dfluxdiMatrix', '[.02 .03 .025 .02;.03 .04 .035 .03;.025 .03 .03 .025;.015 .02 .018 .015]', ...
    'dfluxdxMatrix', '[.1 -.3 .2 .1;.12 -.35 .25 .12;.11 -.33 .22 .11;.08 -.25 .18 .08]', 'Ms', '.002', 'L0', '.004'}];
sine = {'parameterization', [root 'parameterization.sinusoidalBackEMF'], 'idVec1', '[-3 0 4]', 'iqVec1', '[-2 0 1 5]', 'LdMatrix', '[.010 .011 .012 .013;.014 .015 .016 .017;.012 .013 .015 .011]', ...
    'LqMatrix', '[.020 .021 .022 .023;.024 .025 .026 .027;.022 .023 .025 .021]', 'PmMatrix', '[.1 .11 .12 .13;.14 .15 .16 .17;.12 .13 .15 .11]'};
torque_table = {'calculate_torque_matrix', [root 'calculateTorqueMatrix.no'], 'TorqueMatrix', '[1 2 3 1;0 .1 .2 0;2 1 4 2;5 3 2 5]'};
empirical = {'loss_param', [root 'ironLossesExtended.empirical'], 'losses_oc', '[1 2 3]', 'losses_sc', '[4 5 6]', 'Isc_losses', '3'};
% 세 번째, 네 번째 방식의 표: 바탕값 + 폭·((번호·배수) mod 17), 각도 끝은 처음과 같다
code3 = @(base, scale, factor) table_text(wrap(base + scale*reshape(mod((1:48)*factor, 17), 3, 4, 4)));
code4 = @(base, scale, factor) table_text(wrap(base + scale*reshape(mod((1:108)*factor, 17), 3, 3, 3, 4)));
three = [common {'SourceFile', [file 'fem_motor_3D'], 'N', '4', 'idVec', '[-3 0 4]', 'iqVec', '[-2 0 1 5]', 'xVec', '[0 20 50 90]', 'dfluxAdiaMatrix3D', code3(.03, .001, 5), ...
    'dfluxAdibMatrix3D', code3(-.004, -.0002, 7), 'dfluxAdicMatrix3D', code3(-.003, -.0002, 3), 'dfluxAdxMatrix3D', code3(-.1, .02, 11), 'TorqueMatrix3D', code3(-1, .2, 13)}];
four = [common {'SourceFile', [file 'fem_motor_4D'], 'N', '4', 'iaVec', '[-2 0 3]', 'ibVec', '[-1 0 2]', 'icVec', '[-3 0 1]', 'xVec', '[0 20 50 90]', 'dfluxAdiaMatrix', code4(.03, .001, 5), ...
    'dfluxAdibMatrix', code4(-.004, -.0002, 7), 'dfluxAdicMatrix', code4(-.003, -.0002, 3), 'dfluxAdxMatrix', code4(-.1, .02, 11), 'TorqueMatrix', code4(-1, .2, 13)}];
M = machine_tables();
flux = @(form) [common {'SourceFile', [file 'fem_motor_dq0'], 'nPolePairs', '4', 'L0', '.004', 'param_dq0', [root 'fluxTabulationOption.' form], 'expose_neutral_port', [root 'exposeNeutralPort.yes'], ...
    'idVec2', mat2str(M.id), 'iqVec2', mat2str(M.iq), 'xVec2', mat2str(M.x), 'magVec2', mat2str(M.I), 'betaVec2', mat2str(M.B), 'fluxD_dq0', table_text(M.Fd), 'fluxQ_dq0', table_text(M.Fq), ...
    'fluxA_dq0', table_text(M.Fa), 'Torque_dq0', table_text(M.T), 'fluxD_IBX', table_text(M.Pd), 'fluxQ_IBX', table_text(M.Pq), 'fluxA_IBX', table_text(M.Pa), 'Torque_IBX', table_text(M.PT)}];
[d, q] = ndgrid(M.id, M.iq);
base = .01*(3 + .1*d + .2*q + .05*d.*q/6);
[i, b] = ndgrid(M.I, M.B);
polar_base = .01*(1 + i + .001*b);
names = {'rotorLossCoeff_k_h', 'rotorLossCoeff_k_J', 'rotorLossCoeff_k_ex', 'statorLossCoeff_k_h', 'statorLossCoeff_k_J', 'statorLossCoeff_k_ex'};
weight = [1 .1 .3 2 .2 .6];
loss = {'wVec', '[50 200]', 'wVec_unit', 'rad/s', 'rotorLossTable_DQ', table_text(cat(3, base, 3*base)), 'statorLossTable_DQ', table_text(cat(3, 2*base, 5*base))};
for k = 1:6, loss = [loss {[names{k} '_DQ'], table_text(weight(k)*base), [names{k} '_IB'], table_text(weight(k)*polar_base)}]; end %#ok<AGROW>
columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'i_a', 'ia_A', 'A'; 'i_b', 'ib_A', 'A'; 'i_c', 'ic_A', 'A'; 'angular_position', 'angle_deg', 'deg'; 'electrical_torque', 'electric_torque_Nm', 'N*m'};
iron = [columns; {'iron_losses_rotor', 'rotor_iron_loss_W', 'W'; 'iron_losses_stator', 'stator_iron_loss_W', 'W'}];
one = @(name, parameters, supply, speed, list) make_spec(name, [{{'Device', source, parameters, ports}}; turn(T, speed); supply], 1, 1000, list, 1e-7);
small = phase_currents(T, [-1.9 1.4 .5], [2.1 -.6 1.5]);
large = phase_currents(T, [-9 5 4.3], [9 -5 -3.7]);
voltage = {};
wave = {2, .4, 3; 1.5, 1, 2; 1, 2, 1};
for k = 1:3
  p = char('a' + k - 1);
  voltage = [voltage; {T.sine_signal(['Wave' p], ['w' p], wave{k, 1}, 0, wave{k, 3}, wave{k, 2}); T.voltage_source(['Source' p], ['w' p], ['e' p]); T.resistor(['Line' p], ['e' p], p, .1)}]; %#ok<AGROW>
end
cases = {
  one('fp_2d', flat, phase_currents(T, [-3 1.4 .5], [5 -.6 1.5]), 2*pi, columns)
  one('fp_2d_table', [flat torque_table], phase_currents(T, [-3 1.4 .5], [5 -.6 1.5]), 2*pi, columns)
  one('fp_2d_loss', [flat empirical], small, 20, [columns; {'Vm_losses', 'main_flux_loss_W', 'W'; 'Vd_losses', 'cross_tooth_loss_W', 'W'}])
  one('fp_2d_sine', [flat sine], voltage, 5, columns)
  one('fp_3d', three, phase_currents(T, [-5 1.4 .5], [6 -.6 1.5]), 2*pi, columns)
  one('fp_4d', four, phase_currents(T, [-3 1.4 .5], [5 -2 1.5]), 2*pi, columns)
  one('fp_dq', flux('DQcartesian'), large, 2*pi, columns)
  one('fp_dq_polar', flux('DQpolar'), large, 2*pi, columns)
  one('fp_a', flux('Acartesian'), large, 2*pi, columns)
  one('fp_a_polar', flux('Apolar'), large, 2*pi, columns)
  one('fp_dq_park', [flux('DQcartesian') {'parks_type', [root 'parksType.DleadsQ_AphaseToQaxis']}], small, 2*pi, columns)
  one('fp_dq_smooth', [flux('DQcartesian') smooth], small, 2*pi, columns)
  one('fp_dq_loss', [flux('DQcartesian') loss {'loss_param', [root 'ironLossesExtended.tabulated']}], small, 30, iron)
  one('fp_dq_loss_speed', [flux('DQcartesian') loss {'loss_param', [root 'ironLossesExtended.tabulated3D']}], small, 100, iron)}';
end

function values = wrap(values)
% 마지막 각도의 값을 처음 각도의 값과 같게 한다
n = size(values);
flat = reshape(values, [], n(end));
flat(:, end) = flat(:, 1);
values = reshape(flat, n);
end

% ---------- FEM-Parameterized Synchronous Machine ----------
function cases = synchronous_cases(T)
source = 'ee_lib/Electromechanical/Synchronous/FEM-Parameterized~Synchronous Machine';
current = [0 2 6]; advance = [-180 -90 0 90 180]; field = [0 2 5]; angle = 0:7.5:90;
[i, b, k, x] = ndgrid(current, advance, field, angle);
d = -i.*sind(b); q = i.*cosd(b); th = 4*x;
Fd = .03*d - .0012*d.*abs(d) + (.05*k - .003*k.^2).*(1 - .02*d) + (.004 + .001*k.^1.5).*cosd(th + 15).*(1 + .1*d);
Fq = .04*q - .001*q.*abs(q) - .001*k.*q + .003*sind(th + 20);
Tq = .6*q + .05*d.*q + .2*k.*q + .1*sind(th + 10);
base = .01*(1 + i(:, :, :, 1) + .5*k(:, :, :, 1) + .001*b(:, :, :, 1));
names = {'rotorLossCoeff_k_h_IB', 'rotorLossCoeff_k_J_IB', 'rotorLossCoeff_k_ex_IB', 'statorLossCoeff_k_h_IB', 'statorLossCoeff_k_J_IB', 'statorLossCoeff_k_ex_IB'};
weight = [1 .1 .3 2 .2 .6];
none = {}; loss = {};
for n = 1:6, none = [none {names{n}, 'zeros(3,5,3)'}]; loss = [loss {names{n}, table_text(weight(n)*base)}]; end %#ok<AGROW>
parameters = {'port_option', 'ee.enum.threePhasePort.expanded', 'expose_neutral_port', 'true', 'parks_type', 'ee.enum.fem_motor.parksType.QleadsD_AphaseToDaxis', 'nPolePairs', '4', ...
    'magVec', mat2str(current), 'betaVec', mat2str(advance), 'ifVec', mat2str(field), 'xVec', mat2str(angle), 'fluxA', table_text(Fd.*cosd(th) - Fq.*sind(th)), 'TorqueMat', table_text(Tq), ...
    'Rs', '.5', 'Rf', '2', 'L0', '.004', 'Inertia', '1e-6', 'angular_position', '0', 'angular_position_specify', 'on', 'angular_position_priority', 'High'};
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'ground', 'R1', 'f', 'R2', 'ground', 'R3', 'shaft', 'R4', 'rground'};
excite = @(first, last) {T.current_source('SourceF', 'if', 'f'); ramp('RampF', 'if', first, last, 1)};
columns = {'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'fdp.v', 'vf_V', 'V'; 'i_a', 'ia_A', 'A'; 'i_b', 'ib_A', 'A'; 'i_c', 'ic_A', 'A'; 'i_f', 'if_A', 'A'
           'angular_position', 'angle_deg', 'deg'; 'electrical_torque', 'electric_torque_Nm', 'N*m'; 'iron_losses_rotor', 'rotor_iron_loss_W', 'W'; 'iron_losses_stator', 'stator_iron_loss_W', 'W'};
one = @(name, extra, supply, speed) make_spec(name, [{{'Device', source, [parameters extra], ports}}; turn(T, speed); supply], 1, 1000, columns, 1e-7);
cases = {
  one('fs_stator', none, [phase_currents(T, [-9 5 4.3], [9 -5 -3.7]); excite(3, 3)], 2*pi)
  one('fs_field', none, [phase_currents(T, [2.1 -1.2 -.4], [2.1 -1.2 -.4]); excite(-1, 7)], 2*pi)
  one('fs_loss', loss, [phase_currents(T, [2.1 -1.2 -.4], [9 -6 -3]); excite(3, 3)], -40)}';
end

% ---------- FEM-Parameterized Induction Machine ----------
function cases = induction_cases(T)
squirrel = 'ee_lib/Electromechanical/Asynchronous/FEM-Parameterized~Induction Machine~(Squirrel Cage)';
wound = 'ee_lib/Electromechanical/Asynchronous/FEM-Parameterized~Induction Machine~(Wound Rotor)';
neutral = 'ee_lib/Connectors & References/Grounded Neutral~(Three-Phase)';
parameters = {'iDSvec', '[0 2 6]', 'iQSvec', '[0 3 8]', 'fluxDs_DQ', '[0 0 0;.4 .38 .34;.8 .77 .7]', 'fluxQs_DQ', '[0 .03 .07;0 .028 .066;0 .025 .06]', 'Rs', '1', 'Rr_d', '1.5', 'nPolePairs', '2', ...
    'Inertia', '.02', 'lam', '.01', 'i_d', '1', 'i_d_specify', 'on', 'i_d_priority', 'High'};
frequency = {'tabulateRotorResistanceWithFreq', 'true', 'frVec', '[0 5 20 50]', 'RrdVec', '[1.5 1.8 2.5 3.5]'};
smooth = {'interp_method', 'simscape.enum.interpolation.smooth'};
ports = {'L1', 's1', 'L2', 's2', 'R1', 'shaft', 'R2', 'rground'};
supply = {{'Grid', 'ee_lib/Sources/Voltage Source~(Three-Phase)', {'vline_rms', '110', 'freq', '50'}, {'L1', 'ground', 'R1', 's1'}}; {'StatorEnd', neutral, {}, {'L1', 's2'}}};
frame = {{'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}};
load = {{'RotorLoad', 'ee_lib/Passive/RLC Assemblies/RLC~(Three-Phase)', {'R', '2'}, {'L1', 'r1', 'R1', 'r3'}}; {'LoadEnd', neutral, {}, {'L1', 'r3'}}; {'RotorEnd', neutral, {}, {'L1', 'r2'}}};
columns = {'V', 'v', 'V'; 'I', 'i', 'A'; 'thetaElecStator', 'flux_angle_deg', 'deg'; 'angular_velocity', 'speed_rad_per_s', 'rad/s'; 'i_ds', 'ids_A', 'A'; 'i_qs', 'iqs_A', 'A'; 'i_dr_d', 'idr_A', 'A'
           'lambda_ds', 'flux_ds_Wb', 'Wb'; 'lambda_qs', 'flux_qs_Wb', 'Wb'; 'lambda_dr_d', 'flux_dr_Wb', 'Wb'; 'omega_slip', 'slip_rad_per_s', 'rad/s'; 'electrical_torque', 'electric_torque_Nm', 'N*m'; 'powerDissipated', 'copper_loss_W', 'W'};
rotor = [columns; {'v_dr_d', 'vdr_V', 'V'; 'v_qr_d', 'vqr_V', 'V'}];
one = @(name, extra) make_spec(name, [{{'Device', squirrel, [parameters extra], ports}}; supply; turn(T, 130)], .02, 2000, columns, 'local');
cases = {
  one('fi_squirrel', {})
  one('fi_frequency', frequency)
  one('fi_smooth', smooth)
  make_spec('fi_free', [{{'Device', squirrel, parameters, ports}}; supply; frame], .02, 2000, columns, 'local')
  make_spec('fi_wound', [{{'Device', wound, parameters, [ports {'R3', 'r1', 'R4', 'r2'}]}}; supply; load; turn(T, 130)], .02, 2000, rotor, 'local')}';
end

% ---------- Motor & Drive (System Level) ----------
function cases = drive_cases(T)
source = 'ee_lib/Electromechanical/Motor & Drive~(System Level)';
root = 'ee.enum.electromech.';
option = @(name) {'losses_param', [root 'motorAndDrive.lossParameterization.' name]};
ports = {'L1', 'p', 'L2', 'order', 'L3', 'shaft', 'R1', 'ground', 'R2', 'out', 'R3', 'rground'};
common = {'T_t', '[.10 .08 .05 0]', 'w_t', '[0 200 500 800]', 'w_t_unit', 'rad/s', 'J', '5e-6', 'lam', '1e-5'};
single = {'eff', '80', 'w_eff', '300', 'w_eff_unit', 'rad/s', 'T_eff', '.05', 'Piron', '.4', 'Pbase', '.3'};
fast = {'Tc', '1e-4'};
wide = {'T_t', '[.10 .08 .05 .04]', 'w_t', '[0 200 500 1500]'};
tables = [fast {'w_eff_vec', '[-400 -100 0 150 400]', 'w_eff_vec_unit', 'rad/s', 'T_eff_vec', '[0 .03 .06 .09]', 'losses_mat', '[2 2.5 3 4;1 1.2 1.5 2;.5 .6 .8 1.2;1.1 1.4 1.7 2.3;2.2 2.6 3.3 4.5]', ...
    'efficiency_mat', '[80 82 85 83;75 78 80 81;50 55 60 65;76 79 82 81;81 84 86 85]'}];
supply = {T.dc_voltage('Supply', 'p', 24)};
frame = {{'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}};
sweep = @(last) {frame{1}; {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}; ramp('Speed', 'speed', -last, last, 1)};
order = @(value) {T.constant_signal('Order', 'order', value)};
columns = {'v', 'v_V', 'V'; 'i', 'i_A', 'A'; 'Omega', 'speed_rad_per_s', 'rad/s'; 'torque_ref', 'lagged_order_Nm', 'N*m'; 'torqueLimit', 'limit_Nm', 'N*m'; 'torque_elec', 'electric_torque_Nm', 'N*m'; 't', 'port_torque_Nm', 'N*m'; 'power_dissipated', 'loss_W', 'W'};
one = @(name, parameters, motion, command, stop_s) make_spec(name, [{{'Device', source, [common parameters], ports}}; supply; motion; command], stop_s, 1000, columns, 1e-7);
cases = {
  one('md_step', single, turn(T, 100), {T.step_signal('Order', 'order', .02, 0, .05)}, .2)
  one('md_speed', [single fast], sweep(900), order(.2), 1)
  one('md_power', [single fast {'torque_speed_param', [root 'envelope.torque_power'], 'torque_max', '.1', 'power_max', '30'}], sweep(900), order(.2), 1)
  one('md_loss', [tables wide option('TabulatedLossDataAsAFunctionOfSpeedAndTorque')], sweep(1300), order(.039), 1)
  one('md_loss_torque', [tables option('TabulatedLossDataAsAFunctionOfSpeedAndTorque')], turn(T, 50), {ramp('Order', 'order', -.12, .12, 1)}, 1)
  one('md_efficiency', [tables option('TabulatedEfficiencyDataAsAFunctionOfSpeedAndTorque')], sweep(500), order(.045), 1)
  one('md_envelope', [single fast {'torque_speed_param', [root 'envelope.tabulated2D'], 'T_t_2D', '[.05 .1 .12;.04 .09 .11;.02 .06 .08;0 0 .03]', 'vdc_t', '[6 20 30]'}], sweep(900), order(.2), 1)
  one('md_overtorque', [single {'Tc', '1e-3', 'overtorque_param', [root 'overtorque.yes'], 'T_t_intermittent', '[.3 .24 .15 0]', 'time_overtorque', '.05', 'time_recover', '.12'}], turn(T, 100), {T.sine_signal('Order', 'order', .2, 0, 4, 0)}, 1)
  make_spec('md_switch', [{{'Device', source, [common single {'EnableSwitch', 'true'}], [ports {'L4', 'switch'}]}}; supply; turn(T, 100); order(.05); {T.step_signal('Switch', 'switch', .1, 1, 0)}], .2, 1000, columns, 1e-7)
  one('md_free', [single {'J', '1e-4', 'speed0', '100', 'speed0_unit', 'rad/s'}], frame, {T.step_signal('Order', 'order', .05, 0, .05)}, .5)}';
end

% ---------- Environment Parameters ----------
function cases = environment_cases(T)
folder = 'ee_lib/Additional~Components/';
environment = @(kelvin, siemens) {{'Environment', 'ee_lib/Utilities/Environment~Parameters', {'Temperature', num2str(kelvin), 'GMIN', num2str(siemens)}, {'R1', 'd'}}};
sweep = @(first, last) {ramp('Volt', 'volt', first, last, 1); T.voltage_source('Supply', 'volt', 'd')};
diode = {{'Device', [folder 'SPICE Semiconductors/SPICE Diode'], {'IS', '1e-12', 'RS', '.5', 'N', '1.2'}, {'L1', 'd', 'R1', 'ground'}}};
nmos = {{'Device', [folder 'SPICE Semiconductors/SPICE NMOS'], {'VTO', '1', 'KP', '2e-3', 'LAMBDA', '.02', 'IS', '1e-13'}, {'L1', 'g', 'R1', 'd', 'R2', 'ground', 'R3', 'ground'}}; T.dc_voltage('Gate', 'g', 3)};
resistor = {{'Device', [folder 'SPICE Passives/SPICE Resistor'], {'R', '100', 'TC1', '.004', 'TC2', '1e-5'}, {'L1', 'd', 'R1', 'ground'}}};
two = {'Supply#v', 'v_V', 'V'; 'Supply#i', 'supply_current_A', 'A'};
one = @(name, device, extra, first, last) make_spec(name, [device; sweep(first, last); extra], 1, 400, two, 1e-9);
cases = {
  one('en_diode', diode, {}, -5, .7)
  one('en_diode_hot', diode, environment(350, 1e-12), -5, .7)
  one('en_diode_gmin', diode, environment(300.15, 1e-6), -5, .7)
  one('en_nmos', nmos, {}, -.4, 5.6)
  one('en_nmos_hot', nmos, environment(350, 1e-6), -.4, 5.6)
  one('en_resistor_hot', resistor, environment(350, 1e-12), -5, .7)}';
end

% ---------- 실행과 저장 ----------
function data = record(T, spec, output_folder, factor)
model = T.model('k313c_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
if ischar(spec.tolerance)
  step_s = 1e-5; if factor > 1, step_s = 2e-5; end
  set_param([model '/Solver'], 'UseLocalSolver', 'on', 'LocalSolverChoice', 'NE_BACKWARD_EULER_ADVANCER', 'LocalSolverSampleTime', num2str(step_s), 'DoFixedCost', 'off');
  tolerance = 1e-6;
else
  tolerance = spec.tolerance*factor;
end
set_param(model, 'RelTol', num2str(tolerance, 17), 'AbsTol', num2str(tolerance/100, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 90);
if numel(result.tout) ~= spec.steps + 1, error('제한 시간 안에 끝나지 않았다 (%d점).', numel(result.tout)); end
data = result.tout(:);
names = {'t_s'};
for k = 1:size(spec.columns, 1)
  % '블록#변수'이면 그 블록의 값을, 아니면 Device의 값을 읽는다
  place = strsplit(spec.columns{k, 1}, '#');
  if numel(place) == 1, place = [{'Device'} place]; end %#ok<AGROW>
  node = result.simlog.(place{1});
  for part = strsplit(place{2}, '.'), node = node.(part{1}); end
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
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_313c_' spec.name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('== %s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
