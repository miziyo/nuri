function result = simscape_lib_electrical_rest4(output_folder, selected, tolerance_factor)
% 작업 173 (정확도 감사 4차 ④): 평균값 변환기, 결합 선로, 가운데 탭 변압기, 송전선, 고조파 필터, 다상·선형·dq0·단상 PMSM,
% 동기기 Model 2.1과 GENTPJ, 단상 유도기 시험 모델을 Simscape Electrical로 푼다.
% 사용법, 파일 이름, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
%
% 가운데 탭 변압기 블록에는 탭 위치 매개변수가 없다 (항상 가운데). fixture (탭 0.4)와 같은 회로를 만들 수 없어 탭 0.5인
% T1p, T2p를 기록한다. 비교는 benchmarks/compare/simscape_changed_cases.jl이 한다.
% 3상 송전선 S1은 정상 성분 속도가 빛보다 빨라 (3.04e5 km/s) 블록이 받지 않는다. C1을 0.012에서 0.013 µF/km로 바꾼 S1p를 기록한다.
% 단상 유도기 (U1~U3), 동기기 (T1, T2, J1, J2)의 벤치마크는 기록을 읽지 않는다. 이것도 같은 비교 스크립트가 읽는다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   DC-DC Converter: L = [제어, 1+, 1−], R = [2+, 2−]. Rectifier: L = [a, b, c], R = [+, −]. Inverter: L = [+, −], R = [a, b, c].
%   Coupled Lines (Pair): L = [1+, 2+], R = [1−, 2−]. Coupled Lines (3상): L = [a1, b1, c1], R = [a2, b2, c2].
%   Center-Tapped: L = [1+, 1−], R = [2+, c, 2−]. Transmission Line: L = [p1, n1], R = [p2, n2].
%   Transmission Line (3상): L = [a1, b1, c1, g1], R = [a2, b2, c2, g2]. Harmonic Filter: L = [a, b, c], R = [(n)].
%   PMSM 4·5상: L = [상..., (n)], R = [R, C]. 6상: L = [~ABC, ~XYZ, n1, n2], R = [R, C]. PMLSM: L = [a, b, c, n], R = [R, C].
%   PMSM (DQ0): L = [D, Q, 0], R = [R, C]. PMSM (단상): L = [+, −], R = [R, C].
%   Model 2.1: L = [fd+, fd−, R, C], R = [pu, a, b, c, n]. GENTPJ: L = [Efd, R, C], R = [pu, a, b, c].
%   Induction Machine (단상): L = [a1, a2, (b1, b2)], R = [pu, R, C].

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'average_converters_D1', 'average_converters_D2', 'average_converters_D3', 'average_converters_D4', ...
    'average_converters_R1', 'average_converters_I1', 'average_converters_I2', 'coupled_lines_C1', 'coupled_lines_C2', ...
    'transformers_lines_T1p', 'transformers_lines_T2p', 'transformers_lines_L1', 'transformers_lines_L2', ...
    'transmission_line_three_phase_P1', 'transmission_line_three_phase_S1p', 'passive_harmonic_filter_S1', ...
    'passive_harmonic_filter_D1', 'passive_harmonic_filter_H1', 'passive_harmonic_filter_N1', 'pmsm_multiphase_F1', ...
    'pmsm_multiphase_F2', 'pmsm_multiphase_F3', 'pmsm_multiphase_F4', 'pmsm_multiphase_F5', 'pmsm_multiphase_F6', ...
    'pmsm_multiphase_D1', 'pmsm_multiphase_S1', 'synchronous_machines_subtransient_T1', 'synchronous_machines_subtransient_T2', ...
    'synchronous_machines_subtransient_J1', 'synchronous_machines_subtransient_J2', 'induction_machine_single_phase_U1', ...
    'induction_machine_single_phase_U2', 'induction_machine_single_phase_U3'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(key) build_case(T, key);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, key)
separator = find(key == '_', 1, 'last');
group = key(1:separator - 1);
name = key(separator + 1:end);
switch group
    case 'average_converters'
        blocks = converter_blocks(T, name);
        times = [0.02, 400];
        if name(1) == 'D'
            times(1) = 0.04;
        end
    case 'coupled_lines'
        blocks = coupled_blocks(T, name);
        times = [20e-3, 400];
    case 'transformers_lines'
        blocks = line_blocks(T, name);
        times = struct('T1p', [50e-3, 400], 'T2p', [50e-3, 400], 'L1', [3e-3, 300], 'L2', [3e-3, 300]).(name);
    case 'transmission_line_three_phase'
        blocks = transmission_blocks(T, name);
        times = [0.04, 40];
    case 'passive_harmonic_filter'
        blocks = filter_blocks(T, name);
        times = [0.05, 50];
    case 'pmsm_multiphase'
        blocks = motor_blocks(T, name);
        times = [0.2, 400];
    case 'synchronous_machines_subtransient'
        blocks = subtransient_blocks(T, name);
        times = [1, 1000];
    case 'induction_machine_single_phase'
        blocks = single_phase_blocks(T, name);
        times = struct('U1', [0.4, 800], 'U2', [0.8, 1600], 'U3', [0.8, 1600]).(name);
end
case_data = struct('blocks', {blocks}, 'stop_s', times(1), 'steps', times(2));
if strcmp(key, 'passive_harmonic_filter_S1')
    % 떠 있는 중성점의 전압이 원천 누설 1e-4 S로만 정해져 AbsTol 1e-12는 첫 걸음을 떼지 못한다 (전압 3.4 kV, 전류 900 A).
    case_data.options = {'AbsTol', '1e-8', 'MaxStep', 'auto'};
end
end

function parameters = expanded()
parameters = {'port_option', 'ee.enum.threePhasePort.expanded'};
end

function block = splitter(label, bundle, nodes)
block = {label, 'ee_lib/Connectors &~References/Phase Splitter', {}, {'L1', bundle, 'R1', nodes{1}, 'R2', nodes{2}, 'R3', nodes{3}}};
end

function block = mechanical(label, parameters, ports)
paths = struct('SpeedSource', 'Mechanical Sources/Ideal Angular Velocity Source', ...
    'RotaryMotion', 'Mechanical Sensors/Ideal Rotational Motion Sensor', ...
    'LinearMotion', 'Mechanical Sensors/Ideal Translational Motion Sensor', 'Torque', 'Mechanical Sensors/Ideal Torque Sensor', ...
    'RotaryDamper', 'Rotational Elements/Rotational Damper', 'Damper', 'Translational Elements/Translational Damper', ...
    'Wall', 'Translational Elements/Mechanical Translational Reference', 'RotaryWall', 'Rotational Elements/Mechanical Rotational Reference');
block = {label, ['fl_lib/Mechanical/' paths.(label)], parameters, ports};
end

function blocks = converter_blocks(T, name)
C = 'ee_lib/Semiconductors &~Converters/Converters/Average-Value';
K = 'ee.enum.converters.';
if name(1) == 'D'
    values = struct('D1', [0.2, 0.4, 48, 5], 'D2', [0.2, 0.3, 24, 10], 'D3', [1, 2, 24, 8], 'D4', [3, 12, 24, 0]).(name);
    parameters = struct('D1', {{'efficiency_fixed', '90'}}, ...
        'D2', {{'converter_type', [K 'dcdctype.boost'], 'efficiency_option', [K 'efficiency.tabulated']}}, ...
        'D3', {{'control_option', [K 'controlinput.current'], 'efficiency_fixed', '95'}}, ...
        'D4', {{'control_option', [K 'controlinput.voltage'], 'efficiency_fixed', '90'}});
    blocks = {T.sine_signal('Command', 'u', values(1), values(2), 50, 0); T.dc_voltage('Supply', 's', values(3))
        T.current_sensor('Current', 's', 'p1', 'y1'); T.voltage_sensor('Voltage', 'p2', 'y2')
        {'Converter', [C ' DC-DC~Converter'], parameters.(name), {'L1', 'u', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', 'ground'}}};
    if strcmp(name, 'D4')
        blocks = [blocks; {T.resistor('Line', 'p2', 'q', 2); T.dc_voltage('Battery', 'q', 14)}];
    else
        blocks = [blocks; {T.resistor('Load', 'p2', 'ground', values(4))}];
    end
elseif strcmp(name, 'R1')
    amplitudes = [325, 300, 340];
    shifts = [0, -2 * pi / 3, 2 * pi / 3];
    nodes = {'sa', 'b', 'c'};
    blocks = {};
    for k = 1:3
        label = sprintf('%d', k);
        blocks = [blocks; {T.sine_signal(['Signal' label], ['u' label], amplitudes(k), 0, 50, shifts(k)); T.voltage_source(['Source' label], ['u' label], nodes{k})}]; %#ok<AGROW>
    end
    blocks = [blocks; {T.current_sensor('Current', 'sa', 'a', 'y1')
        {'Rectifier', [C '~Rectifier~(Three-Phase)'], [expanded(), {'VRated', '400'}], {'L1', 'a', 'L2', 'b', 'L3', 'c', 'R1', 'p', 'R2', 'n'}}
        T.resistor('Load', 'p', 'n', 20); T.voltage_between('Voltage', 'p', 'n', 'y2'); T.voltage_sensor('Positive', 'p', 'y3')}];
else
    if strcmp(name, 'I1')
        supply = T.constant_signal('Signal', 'u', 300);
    else
        supply = T.ramp_signal('Signal', 'u', 120, -3000);
    end
    blocks = {supply; T.voltage_source('Supply', 'u', 's'); T.current_sensor('DCCurrent', 's', 'p', 'y1')
        {'Inverter', [C '~Inverter~(Three-Phase)'], [expanded(), {'PhaseShift', '30'}], {'L1', 'p', 'L2', 'ground', 'R1', 'a', 'R2', 'b', 'R3', 'c'}}
        T.current_sensor('Current', 'a', 'la', 'y2'); T.resistor('LoadA', 'la', 'n', 10); T.resistor('LoadB', 'b', 'n', 10)
        T.resistor('LoadC', 'c', 'n', 10); T.resistor('Neutral', 'n', 'ground', 1e6)};
end
end

function blocks = coupled_blocks(T, name)
general = {'prm', 'ee.enum.coupledLines.parameterization.general'};
blocks = {T.sine_signal('Signal', 'u', 5, 0, 200, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'x', 10)
    T.current_sensor('Current', 'x', 'p1', 'y1')};
if strcmp(name, 'C1')
    values = {'L1', '2e-3', 'L2', '3e-3', 'Lm', '1.5e-3', 'R1', '0.5', 'R2', '0.8', 'Rm', '0.1', 'G1', '1e-3', 'G2', '2e-3'};
    blocks = [blocks; {{'Lines', 'ee_lib/Passive/Lines/Coupled Lines (Pair)', [general, values, T.high_target('i_L1', 0), T.high_target('i_L2', 0)], ...
            {'L1', 'p1', 'L2', 'p2', 'R1', 'ground', 'R2', 'ground'}}
        T.resistor('Load2', 'p2', 'ground', 20); T.voltage_sensor('Voltage2', 'p2', 'y2')}];
else
    values = {'La', '2e-3', 'Lb', '2.5e-3', 'Lc', '3e-3', 'Lmab', '0.8e-3', 'Lmac', '0.5e-3', 'Lmbc', '1e-3', 'Ra', '0.4', 'Rb', '0.5', ...
        'Rc', '0.6', 'Rmab', '0.05', 'Rmac', '0.02', 'Rmbc', '0.08', 'Ga', '1e-3', 'Gb', '1e-3', 'Gc', '1e-3'};
    blocks = [blocks; {{'Lines', 'ee_lib/Passive/Lines/Coupled Lines~(Three-Phase)', [expanded(), general, values], ...
            {'L1', 'p1', 'L2', 'p2', 'L3', 'p3', 'R1', 'ground', 'R2', 'ground', 'R3', 'ground'}}
        T.resistor('Load2', 'p2', 'ground', 15); T.resistor('Load3', 'p3', 'ground', 25)
        T.voltage_sensor('Voltage2', 'p2', 'y2'); T.voltage_sensor('Voltage3', 'p3', 'y3')}];
end
end

function blocks = line_blocks(T, name)
if name(1) == 'T'
    parameters = {'n', '2'};
    if strcmp(name, 'T2p')
        parameters = [parameters, {'modeling_option', 'ee.enum.transformer_option.nonideal'}, T.high_target('i1', 0), ...
            T.high_target('i2p', 0), T.high_target('i2n', 0)];
    end
    % 출력 순서는 fixture와 같다: 1차 전류, 2+ 전압, 2− 전압.
    blocks = {T.sine_signal('Signal', 'u', 10, 0, 60, 0); T.voltage_source('Source', 'u', 's'); T.current_sensor('Current', 's', 'p', 'y1')
        {'Transformer', 'ee_lib/Passive/Transformers/Center-Tapped~Transformer', parameters, ...
            {'L1', 'p', 'L2', 'ground', 'R1', 'top', 'R2', 'ground', 'R3', 'bottom'}}
        T.resistor('LoadA', 'top', 'ground', 20); T.resistor('LoadB', 'ground', 'bottom', 30)
        T.voltage_sensor('VoltageTop', 'top', 'y2'); T.voltage_sensor('VoltageBottom', 'bottom', 'y3')};
    return
end
models = struct('L1', {{'LumpedParameterLSection', '3'}}, 'L2', {{'LumpedParameterPiSection', '2'}});
model = models.(name);
parameters = {'model_type', ['ee.enum.lines.modelType.' model{1}], 'Z0', '40', 'C_unit', 'uF/m', 'C', '1', 'R', '0.5', 'G', '1e-4', 'LEN', '2', 'N', model{2}};
blocks = {T.sine_signal('Signal', 'u', 2, 0, 1000, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'a', 10)
    T.current_sensor('Current', 'a', 'p1', 'y1')
    {'Line', 'ee_lib/Passive/Lines/Transmission Line', parameters, {'L1', 'p1', 'L2', 'ground', 'R1', 'p2'}}
    T.resistor('Load', 'p2', 'ground', 60); T.voltage_sensor('Voltage', 'p2', 'y2')};
end

% 3상 원천 (직렬 R-L, 처음 전류 0) → 상마다 전류 센서 (y1~y3) → 마디 a1, b1, c1.
function blocks = three_phase_source(T, line_V, frequency_Hz, resistance, inductance, extra)
parameters = [{'vline_rms', num2str(line_V, 17), 'freq', num2str(frequency_Hz, 17), 'impedance_option', '4', 'R', num2str(resistance, 17), ...
    'L', num2str(inductance, 17), 'I_specify', 'on', 'I_priority', 'High', 'I', '[0, 0, 0]'}, extra];
blocks = {{'Source', 'ee_lib/Sources/Voltage~Source~(Three-Phase)', parameters, {'L1', 'ground', 'R1', 'bundle'}}
    splitter('Split', 'bundle', {'sa', 'sb', 'sc'}); T.current_sensor('CurrentA', 'sa', 'a1', 'y1')
    T.current_sensor('CurrentB', 'sb', 'b1', 'y2'); T.current_sensor('CurrentC', 'sc', 'c1', 'y3')};
end

function blocks = transmission_blocks(T, name)
if strcmp(name, 'P1')
    values = {'length', '50', 'R', '0.05', 'Rm', '0.01', 'L', '1', 'M', '0.3', 'Cl', '0.004', 'Cg', '0.01', 'N', '3', 'R_parasitic', '3', 'G_parasitic', '1e-6'};
else
    values = {'length', '80', 'prm', 'ee.enum.lines.parameterization3ph.posZeroSeqParam', 'Rpos', '0.03', 'Rzero', '0.12', 'Lpos', '0.9', ...
        'Lzero', '2.7', 'Cpos', '0.013', 'Czero', '0.008', 'N', '1', 'R_parasitic', '2', 'G_parasitic', '0'};
end
blocks = [three_phase_source(T, 11e3, 50, 0.5, 0.01, {})
    {{'Line', 'ee_lib/Passive/Lines/Transmission~Line~(Three-Phase)', [expanded(), values], ...
        {'L1', 'a1', 'L2', 'b1', 'L3', 'c1', 'L4', 'ground', 'R1', 'a2', 'R2', 'b2', 'R3', 'c2', 'R4', 'ground'}}
    T.voltage_sensor('Voltage', 'a2', 'y4')}];
for p = 'abc'
    blocks = [blocks; {T.resistor(['LoadR' p], [p '2'], ['l' p], 50); T.inductor(['LoadL' p], ['l' p], 'ground', 0.1, 0)}]; %#ok<AGROW>
end
end

function blocks = filter_blocks(T, name)
type = 'ee.enum.filtertype.';
connection = 'ee.enum.filterconnection.';
values = struct('S1', {{'type_option', [type 'BPsingle'], 'connection_option', [connection 'Y'], 'ftuned', '300', 'qfactor', '20'}}, ...
    'D1', {{'type_option', [type 'BPdouble'], 'connection_option', [connection 'delta'], 'ftuned1', '420', 'ftuned2', '660', 'qfactor', '10'}}, ...
    'H1', {{'type_option', [type 'HPsecondorder'], 'connection_option', [connection 'Yg'], 'ftuned', '420', 'qfactor', '5'}}, ...
    'N1', {{'type_option', [type 'BPsingle'], 'connection_option', [connection 'Yn'], 'ftuned', '660', 'qfactor', '30'}});
% 원천 인덕터 전류가 0이면 단자 전류는 누설 G v이므로 단자 전류의 목표값은 두지 않는다.
harmonics = {'I_specify', 'off', 'harmonic_option', '1', 'harmonic_orders', '[5, 7, 11]', 'harmonic_ratios', '[0.04, 0.04, 0.04]', 'G_parasitic', '1e-4'};
ports = {'L1', 'a1', 'L2', 'b1', 'L3', 'c1'};
neutral = {};
if strcmp(name, 'N1')
    ports = [ports, {'R1', 'n'}];
    neutral = {T.resistor('Neutral', 'n', 'ground', 2)};
end
parameters = [expanded(), {'QRated', '1e6', 'VRated', '4160', 'FRated', '60'}, values.(name)];
blocks = [three_phase_source(T, 4160, 60, 0.05, 1e-3, harmonics)
    {{'Filter', 'ee_lib/Passive/Passive Harmonic~Filter (Three-Phase)', parameters, ports}; T.voltage_sensor('Voltage', 'a1', 'y4')}; neutral];
end

function parameters = zero_targets(T, variables)
parameters = {};
for k = 1:numel(variables)
    parameters = [parameters, T.high_target(variables{k}, 0)]; %#ok<AGROW>
end
end

function parameters = rotor_target(speed_rad_s, angle_rad)
parameters = {'angular_velocity_unit', 'rad/s', 'angular_velocity_specify', 'on', 'angular_velocity_priority', 'High', ...
    'angular_velocity', num2str(speed_rad_s, 17), 'angular_position_unit', 'rad', 'angular_position_specify', 'on', ...
    'angular_position_priority', 'High', 'angular_position', num2str(angle_rad, 17)};
end

function blocks = rotary_load(damping, output)
blocks = {mechanical('RotaryDamper', {'D', num2str(damping, 17)}, {'L1', 'r', 'R1', 'mground'})
    mechanical('RotaryMotion', {}, {'L1', 'r', 'R1', 'mground', 'R2', output}); mechanical('RotaryWall', {}, {'L1', 'mground'})};
end

function blocks = motor_blocks(T, name)
P = 'ee_lib/Electromechanical/Permanent Magnet/';
rotor = {'R1', 'r', 'R2', 'mground'};
if strcmp(name, 'D1')
    parameters = [{'nPolePairs', '2', 'pm_flux_linkage', '0.1', 'Ld', '2e-3', 'Lq', '3e-3', 'L0', '1e-3', 'Rs', '0.5', 'J', '0.01', 'lam', '1e-3'}, ...
        zero_targets(T, {'i_d', 'i_q'}), rotor_target(100, 0)];
    blocks = [{T.dc_voltage('SourceD', 'vd', -5); T.dc_voltage('SourceQ', 'vq', 30); T.sine_signal('Signal0', 'u0', 2, 0, 50, 0)
        T.voltage_source('Source0', 'u0', 'v0'); T.current_sensor('CurrentD', 'vd', 'd', 'y1'); T.current_sensor('CurrentQ', 'vq', 'q', 'y2')
        {'Machine', [P 'PMSM (DQ0)'], parameters, [{'L1', 'd', 'L2', 'q', 'L3', 'v0'}, rotor]}}; rotary_load(1e-3, 'y3')];
    return
elseif strcmp(name, 'S1')
    parameters = [{'J', '1e-3'}, zero_targets(T, {'i'}), rotor_target(2 * pi * 50 / 2, 0)];
    blocks = [{T.sine_signal('Signal', 'u', 230 * sqrt(2), 0, 50, 0); T.voltage_source('Source', 'u', 's'); T.current_sensor('Current', 's', 'p', 'y1')
        {'Machine', [P 'PMSM (Single-Phase)'], parameters, [{'L1', 'p', 'L2', 'ground'}, rotor]}}; rotary_load(1e-5, 'y2')];
    return
end
five = [0, 72, 144, -144, -72];
four = [0, 90, 180, -90];
angles = struct('F1', five, 'F2', five, 'F3', four, 'F4', four, 'F5', [0, 120, -120, 30, 150, -90], 'F6', [0, 120, -120]).(name);
amplitude = struct('F1', 40, 'F2', 60, 'F3', 40, 'F4', 50, 'F5', 40, 'F6', 40).(name);
electrical = {'pm_flux_linkage', '0.1', 'Ld', '2e-3', 'Lq', '3e-3', 'L0', '1e-3', 'Rs', '0.5'};
rotary = [electrical, {'nPolePairs', '2', 'J', '0.01', 'lam', '1e-3'}, rotor_target(2 * pi * 50 / 2, 0.3)];
stator = [{'i_ds', 'i_qs'}, struct('F1', {{'i_x', 'i_y'}}, 'F2', {{'i_x', 'i_y'}}, 'F3', {{'i_x'}}, 'F4', {{'i_x'}}, ...
    'F5', {{'i_z1', 'i_z2'}}, 'F6', {{}}).(name)];
count = numel(angles);
nodes = {'a', 'b', 'c', 'd', 'e', 'f'};
blocks = {};
for k = 1:count
    label = sprintf('%d', k);
    terminals = {'s1', 's2', 'c', 'd', 'e', 'f'};
    blocks = [blocks; {T.sine_signal(['Signal' label], ['u' label], amplitude, 0, 50, -deg2rad(angles(k)))
        T.voltage_source(['Source' label], ['u' label], terminals{k})}]; %#ok<AGROW>
end
blocks = [blocks; {T.current_sensor('CurrentA', 's1', 'x1', 'y1'); T.resistor('LineA', 'x1', 'a', 1); T.current_sensor('CurrentB', 's2', 'b', 'y2')}];
ports = {};
for k = 1:min(count, 5)
    ports = [ports, {sprintf('L%d', k), nodes{k}}]; %#ok<AGROW>
end
load = rotary_load(1e-3, 'y3');
switch name
    case 'F1'
        library = [P 'PMSM (Five-Phase)'];
        parameters = rotary;
        ports = [ports, {'L6', 'ground'}];
    case 'F2'
        library = [P 'PMSM (Five-Phase)'];
        parameters = [{'winding_type', 'ee.enum.statorconnection5ph.pentacle', 'stator_param', 'ee.enum.statorparam.LsLmMs', 'Ls', '2.5e-3', ...
            'Lm', '-0.2e-3', 'Ms', '0.3e-3', 'axes_param', 'ee.enum.rotorangle.qaxis'}, rotary];
    case 'F3'
        library = [P 'PMSM (Four-Phase)'];
        parameters = [{'zero_sequence', 'ee.enum.park.zerosequence.exclude', 'pmflux_param', 'ee.enum.pmflux.torqueconstant', 'torque_constant', '0.2'}, rotary];
    case 'F4'
        library = [P 'PMSM (Four-Phase)'];
        parameters = [{'winding_type', 'ee.enum.statorconnection4ph.square'}, rotary];
    case 'F5'
        library = [P 'PMSM (Six-Phase)'];
        parameters = rotary;
        ports = {'L1', 'abc', 'L2', 'xyz', 'L3', 'ground', 'L4', 'ground'};
        load = [load; {splitter('Split1', 'abc', {'a', 'b', 'c'}); splitter('Split2', 'xyz', {'d', 'e', 'f'})}];
    case 'F6'
        library = [P 'PMLSM'];
        stator = {'i_d', 'i_q'};
        parameters = [expanded(), electrical, {'polarPitch', '0.05', 'M', '2', 'linear_velocity_unit', 'm/s', 'linear_velocity_specify', 'on', ...
            'linear_velocity_priority', 'High', 'linear_velocity', '5', 'linear_position_unit', 'm', 'linear_position_specify', 'on', ...
            'linear_position_priority', 'High', 'linear_position', '0.01'}];
        ports = [ports, {'L4', 'ground'}];
        load = {mechanical('Damper', {'D', '1'}, {'L1', 'r', 'R1', 'mground'}); mechanical('Wall', {}, {'L1', 'mground'})
            mechanical('LinearMotion', {}, {'L1', 'r', 'R1', 'mground', 'R2', 'y3'})};
end
blocks = [blocks; {{'Machine', library, [parameters, zero_targets(T, stator)], [ports, rotor]}}; load];
end

function blocks = subtransient_blocks(T, name)
E = 'ee_lib/Electromechanical/Synchronous/Synchronous Machine~';
load_Ohm = 10;
if name(2) == '2'
    load_Ohm = 1e6;
end
rating = [expanded(), {'SRated', '1e4', 'VRated', '400', 'FRated', '50', 'nPolePairs', '2', 'initialization_option', 'ee.enum.sm.initialization.mechanical', ...
    'angular_position_diff_unit', 'rad', 'angular_position_diff_specify', 'on', 'angular_position_diff_priority', 'High', 'angular_position_diff', '0'}];
if name(1) == 'T'
    % 계자 전압 = 계자 저항 (R_fd S/(L_adu I_fd0)²) · I_fd0 (E_fd = 1).
    field_V = 0.0006 * 1e4 / (1.66 * 1300)^2 * 1300;
    machine = {T.dc_voltage('Field', 'f', field_V); {'Machine', [E 'Model 2.1'], [rating, zero_targets(T, {'eddd', 'eqd', 'eqdd'})], ...
        {'L1', 'f', 'L2', 'ground', 'L3', 'r', 'L4', 'mground', 'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'ground'}}};
else
    machine = {T.constant_signal('Field', 'f', 1); {'Machine', [E 'GENTPJ'], [rating, zero_targets(T, {'pu_Edd', 'pu_Eddd', 'pu_Eqd', 'pu_Eqdd'})], ...
        {'L1', 'f', 'L2', 'r', 'L3', 'mground', 'R2', 'a', 'R3', 'b', 'R4', 'c'}}};
end
blocks = [machine; {T.constant_signal('Speed', 'w0', 2 * pi * 50 / 2); mechanical('SpeedSource', {}, {'L1', 'w', 'R1', 'w0', 'R2', 'mground'})
    mechanical('RotaryWall', {}, {'L1', 'mground'}); T.voltage_sensor('Voltage', 'a', 'y1'); T.current_sensor('Current', 'a', 'la', 'y2')
    mechanical('Torque', {}, {'L1', 'w', 'R1', 'r', 'R2', 'y3'})
    T.resistor('LoadA', 'la', 'ground', load_Ohm); T.resistor('LoadB', 'b', 'ground', load_Ohm); T.resistor('LoadC', 'c', 'ground', load_Ohm)}];
end

function blocks = single_phase_blocks(T, name)
types = struct('U1', 'twowindings', 'U2', 'capacitorstartrun', 'U3', 'splitphase');
parameters = [{'type_option', ['ee.enum.asm.singlePhaseConfig.' types.(name)], 'J', '0.002', 'lam', '1e-4'}, ...
    zero_targets(T, {'psids', 'psiqs', 'psidr', 'psiqr'})];
ports = {'L1', 'a1', 'L2', 'ground', 'R2', 'r', 'R3', 'mground'};
blocks = {T.sine_signal('Signal', 'u', 220 * sqrt(2), 0, 60, 0); T.voltage_source('Source', 'u', 's'); T.current_sensor('Current', 's', 'a1', 'y1')
    mechanical('RotaryMotion', {}, {'L1', 'r', 'R1', 'mground', 'R2', 'y2'}); mechanical('RotaryWall', {}, {'L1', 'mground'})};
if strcmp(name, 'U1')
    ports = [ports, {'L3', 'b1', 'L4', 'ground'}];
    blocks = [blocks; {T.sine_signal('Signal2', 'u2', 220 * sqrt(2), 0, 60, pi / 2); T.voltage_source('Source2', 'u2', 'b1')}];
end
blocks = [blocks; {{'Machine', 'ee_lib/Electromechanical/Asynchronous/Induction Machine~(Single-Phase)', parameters, ports}}];
end
