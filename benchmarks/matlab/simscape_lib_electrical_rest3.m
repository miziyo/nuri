function result = simscape_lib_electrical_rest3(output_folder, selected, tolerance_factor)
% 작업 173 (정확도 감사 4차 ③): 센서, 전기-열 변환기, 열 모델, 권선과 자기 소자, 솔레노이드, 압전, 풍력 터빈, 기계 전력원 시험 모델을
% Simscape Electrical로 푼다. 사용법, 파일 이름, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   Current and Voltage Sensor (펼친 포트): L = [a1, b1, c1], R = [V, I, a2, b2, c2]. Current Sensor (3상): L = [~1], R = [I, ~2].
%   Power Sensor (3상): L = [a1, b1, c1, P, Q], R = [a2, b2, c2]. Power Sensor: L = [s, +, −], R = [P].
%   Line Voltage Sensor: L = [~], R = [V]. Phase Voltage Sensor: L = [a1, b1, c1], R = [V, a2, b2, c2].
%   PS Sensor, Strain Gauge: L = [입력], R = [+, −]. Gyro, Accelerometer: L = [R], R = [+, −]. Proximity: L = [Z, R], R = [+, −].
%   Resolver: L = [p1, p2, R, C], R = [x1, x2, y1, y2]. Hall: L = [R, C], R = [yp, yn, xp, xn]. Incremental: L = [R, C], R = [A, B, Z, REF].
%   Thermistor, PTC: L = [A, +], R = [−]. Thermocouple: L = [+, −], R = [A]. Peltier: L = [+, −], R = [A, B].
%   Cauer, Foster: L = [A], R = [B]. Heatsink: L = [(v), A], R = [C]. Mutual Inductor: L = [1+, 1−], R = [2+, 2−, (3+, 3−)].
%   Winding: L = [+, −], R = [N, S]. Reluctance, Eddy Current: L = [N], R = [S]. Variable Gap Capacitor: L = [+, R], R = [−, C].
%   Solenoid, Piezo Stack: L = [+, R], R = [−, C]. Piezo Bender: L = [Ctr, Cro, +], R = [Rtr, Rro, −].
%   Wind Turbine: L = [V, β], R = [R]. Machine Mechanical Power: L = [Pm], R = [R, C].
%   Temperature Sensor: L = [A], R = [B, T]. Heat Flow Rate Source: L = [B (받는 쪽)], R = [A]. 운동 센서: L = [R], R = [C, 속도, 위치].

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'measurement_sensors_M1', 'signal_sensors_S1', 'signal_sensors_S2', 'signal_sensors_S3', 'signal_sensors_S4', ...
    'rotary_sensors_R1', 'rotary_sensors_R2', 'rotary_sensors_R3', 'rotary_sensors_R4', ...
    'electrothermal_T1', 'electrothermal_T2', 'electrothermal_T3', 'electrothermal_T4', 'electrothermal_T5', ...
    'coupled_thermal_H1', 'coupled_thermal_H2', 'coupled_thermal_H3', 'coupled_thermal_H4', 'coupled_thermal_H5', ...
    'coupled_thermal_H6', 'coupled_thermal_H7', 'winding_W1', 'winding_W2', 'variable_gap_capacitor_V1', ...
    'variable_gap_capacitor_D1', 'variable_gap_capacitor_I1', 'solenoid_P1', 'solenoid_Z1', 'piezo_stack_D1', 'piezo_stack_M1', ...
    'piezo_bender_B1', 'piezo_bender_B2', 'magnetic_elements_R1', 'magnetic_elements_R2', 'magnetic_elements_R3', ...
    'magnetic_elements_E1', 'magnetic_elements_E2', 'wind_turbine_W1', 'wind_turbine_I1', 'machine_mechanical_power_G1', ...
    'machine_mechanical_power_M1', 'machine_mechanical_power_L1'};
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
options = {};
switch group
    case 'measurement_sensors'
        blocks = measurement_blocks(T);
        times = [0.04, 200];
    case 'signal_sensors'
        blocks = signal_blocks(T, name);
        times = struct('S1', [1, 200], 'S2', [2, 200], 'S3', [2, 200], 'S4', [1, 200]).(name);
    case 'rotary_sensors'
        blocks = rotary_blocks(T, name);
        times = struct('R1', [0.1, 500], 'R2', [0.01, 400], 'R3', [1.5, 150], 'R4', [1, 200]).(name);
    case 'electrothermal'
        blocks = electrothermal_blocks(T, name);
        times = struct('T1', [20, 200], 'T2', [40, 200], 'T3', [20, 200], 'T4', [60, 200], 'T5', [2, 200]).(name);
    case 'coupled_thermal'
        blocks = thermal_blocks(T, name);
        times = struct('H1', [0.1, 400], 'H2', [5e-3, 400], 'H3', [5, 400], 'H4', [5, 400], 'H5', [600, 400], ...
            'H6', [600, 400], 'H7', [600, 400]).(name);
        if strcmp(name, 'H5')
            % 온도차 0에서 자연 대류 식의 기울기가 무한대라 RelTol 1e-10은 첫 걸음을 떼지 못한다.
            options = {'Solver', 'ode23t', 'RelTol', '1e-8', 'AbsTol', '1e-8'};
        end
    case 'winding'
        blocks = winding_blocks(T, name);
        times = [0.06, 600];
        % 자속이 1e-5 Wb 크기다.
        options = {'AbsTol', '1e-16'};
    case 'variable_gap_capacitor'
        blocks = gap_blocks(T, name);
        times = [0.05, 50];
        % 전하가 1e-9 C, 위치가 1e-5 m 크기다.
        options = {'AbsTol', '1e-18'};
    case 'solenoid'
        blocks = solenoid_blocks(T, name);
        times = struct('P1', [0.2, 40], 'Z1', [0.1, 40]).(name);
    case 'piezo_stack'
        blocks = piezo_blocks(T, name);
        times = struct('D1', [4e-3, 40], 'M1', [2e-3, 40]).(name);
        options = {'AbsTol', '1e-15'};
    case 'piezo_bender'
        blocks = bender_blocks(T, name);
        times = struct('B1', [0.02, 40], 'B2', [0.01, 40]).(name);
        options = {'AbsTol', '1e-15'};
    case 'magnetic_elements'
        blocks = magnetic_blocks(T, name);
        times = [0.06, 600];
        options = {'AbsTol', '1e-16'};
    case 'wind_turbine'
        blocks = turbine_blocks(T, name);
        times = [20, 40];
    case 'machine_mechanical_power'
        blocks = machine_blocks(T, name);
        times = [5, 50];
end
case_data = struct('blocks', {blocks}, 'stop_s', times(1), 'steps', times(2), 'options', {options});
end

function path = sensor(label)
path = ['ee_lib/Sensors &~Transducers/' label];
end

function block = mechanical(label, parameters, ports)
paths = struct('SpeedSource', 'Mechanical Sources/Ideal Angular Velocity Source', ...
    'VelocitySource', 'Mechanical Sources/Ideal Translational Velocity Source', ...
    'RotaryMotion', 'Mechanical Sensors/Ideal Rotational Motion Sensor', ...
    'LinearMotion', 'Mechanical Sensors/Ideal Translational Motion Sensor', ...
    'Torque', 'Mechanical Sensors/Ideal Torque Sensor', 'Mass', 'Translational Elements/Mass', ...
    'Spring', 'Translational Elements/Translational Spring', 'Damper', 'Translational Elements/Translational Damper', ...
    'Inertia', 'Rotational Elements/Inertia', 'RotaryDamper', 'Rotational Elements/Rotational Damper', ...
    'Wall', 'Translational Elements/Mechanical Translational Reference', ...
    'RotaryWall', 'Rotational Elements/Mechanical Rotational Reference');
block = {label, ['fl_lib/Mechanical/' paths.(label)], parameters, ports};
end

% 3상 묶음을 세 절점으로 나눈다.
function block = splitter(label, bundle, nodes)
block = {label, 'ee_lib/Connectors &~References/Phase Splitter', {}, {'L1', bundle, 'R1', nodes{1}, 'R2', nodes{2}, 'R3', nodes{3}}};
end

function blocks = measurement_blocks(T)
expanded = {'port_option', 'ee.enum.threePhasePort.expanded'};
shifts = [0, -120, 120];
phases = 'abc';
blocks = {};
for k = 1:3
    p = phases(k);
    blocks = [blocks; {T.sine_signal(['Signal' p], ['u' p], 10, 0, 50, deg2rad(shifts(k))); T.voltage_source(['Source' p], ['u' p], [p '1'])}]; %#ok<AGROW>
end
blocks = [blocks
    {{'CurrentVoltage', sensor('Current and Voltage~Sensor (Three-Phase)'), [expanded, {'vMeasurementType', 'ee.enum.vmeasurement.lg'}], ...
        {'L1', 'a1', 'L2', 'b1', 'L3', 'c1', 'R2', 'y1', 'R1', 'y2', 'R3', 'a2', 'R4', 'b2', 'R5', 'c2'}}
    splitter('Split2', 'n2', {'a2', 'b2', 'c2'})
    {'Current', sensor('Current Sensor~(Three-Phase)'), {}, {'L1', 'n2', 'R1', 'y3', 'R2', 'n3'}}
    splitter('Split3', 'n3', {'a3', 'b3', 'c3'})
    {'Power3', sensor('Power Sensor~(Three-Phase)'), expanded, ...
        {'L1', 'a3', 'L2', 'b3', 'L3', 'c3', 'L4', 'y4', 'L5', 'y5', 'R1', 'a4', 'R2', 'b4', 'R3', 'c4'}}
    {'Power1', sensor('Power Sensor'), {'measurement_type', '1'}, {'L1', 'a4', 'L2', 'a5', 'L3', 'ground', 'R1', 'y6'}}
    T.resistor('LoadA', 'a5', 'ground', 5); T.resistor('LoadB', 'b4', 'ground', 10); T.resistor('LoadC', 'c4', 'ground', 20)
    splitter('Split1', 'n1', {'a1', 'b1', 'c1'})
    {'Line', sensor('Line Voltage Sensor~(Three-Phase)'), {}, {'L1', 'n1', 'R1', 'y7'}}
    {'Phase', sensor('Phase Voltage Sensor~(Three-Phase)'), expanded, ...
        {'L1', 'a1', 'L2', 'b1', 'L3', 'c1', 'R1', 'y8', 'R2', 'ground', 'R3', 'ground', 'R4', 'ground'}}}];
end

function blocks = signal_blocks(T, name)
wall = mechanical('RotaryWall', {}, {'L1', 'mground'});
switch name
    case 'S1'
        ps = @(label, type, node) {label, sensor('PS Sensor'), {'op_type', type, 'A', '2', 'B', '0.5', 'Ymax', '4', 'Ymin', '0.1'}, ...
            {'L1', 'u', 'R1', node, 'R2', 'ground'}};
        blocks = {T.sine_signal('Signal', 'u', 3, 0, 1, 0); ps('VoltageOut', '1', 'v'); ps('CurrentOut', '2', 'c'); ps('ResistorOut', '3', 'r')
            T.resistor('Load', 'c', 'ground', 100); T.dc_voltage('Probe', 's', 1); T.current_sensor('Current', 's', 'r', 'y1')
            T.voltage_sensor('Voltage1', 'v', 'y2'); T.voltage_sensor('Voltage2', 'c', 'y3')};
    case 'S2'
        blocks = {T.sine_signal('Signal', 'u', deg2rad(200), 0, 1, 0)
            mechanical('SpeedSource', {}, {'L1', 'r', 'R1', 'u', 'R2', 'mground'}); wall
            {'Plain', sensor('Gyro'), {}, {'L1', 'r', 'R1', 'g1', 'R2', 'ground'}}
            {'Filtered', sensor('Gyro'), {'model_dynamics', '1', 'bw_unit', 'Hz', 'bw', '2'}, {'L1', 'r', 'R1', 'g2', 'R2', 'ground'}}
            T.voltage_sensor('Voltage1', 'g1', 'y1'); T.voltage_sensor('Voltage2', 'g2', 'y2')};
    case 'S3'
        blocks = {T.sine_signal('Signal', 'u', 20 / (2 * pi), 0, 1, 0)
            mechanical('VelocitySource', {}, {'L1', 'x', 'R1', 'u', 'R2', 'mground'}); mechanical('Wall', {}, {'L1', 'mground'})
            {'Accelerometer', sensor('Accelerometer'), {'model_dynamics', '1', 'bw_unit', 'Hz', 'bw', '5'}, {'L1', 'x', 'R1', 'a', 'R2', 'ground'}}
            T.voltage_sensor('Voltage', 'a', 'y1')};
    case 'S4'
        proximity = @(label, type, node) {label, sensor('Proximity Sensor'), {'nonc', type}, {'L1', 'z', 'L2', 'r', 'R1', 's', 'R2', node}};
        blocks = {T.sine_signal('Radius', 'r', 0.03, 0, 1, pi / 2); T.constant_signal('Distance', 'z', 0.006); T.dc_voltage('Supply', 's', 5)
            proximity('Open', '1', 'n1'); T.resistor('Load1', 'n1', 'm1', 1e3); T.current_sensor('Current1', 'm1', 'ground', 'y1')
            proximity('Closed', '2', 'n2'); T.resistor('Load2', 'n2', 'm2', 1e3); T.current_sensor('Current2', 'm2', 'ground', 'y2')};
end
end

function blocks = rotary_blocks(T, name)
speeds = struct('R1', 2 * pi * 5, 'R2', 2 * pi * 20, 'R3', 2 * pi * 0.93, 'R4', 2 * pi * 1.3);
blocks = {T.constant_signal('Speed', 'w', speeds.(name)); mechanical('SpeedSource', {}, {'L1', 'r', 'R1', 'w', 'R2', 'mground'})
    mechanical('RotaryWall', {}, {'L1', 'mground'})};
angle = {'theta_unit', 'rad', 'theta_specify', 'on', 'theta_priority', 'High', 'theta', '0'};
switch name
    case {'R1', 'R2'}
        if strcmp(name, 'R1')
            parameters = {'parameterization', '1', 'ratio', '0.5', 'N', '2'};
            amplitude = 10;
        else
            parameters = {'parameterization', '3'};
            amplitude = 5;
        end
        blocks = [blocks; {T.sine_signal('Signal', 'u', amplitude, 0, 1000, 0); T.voltage_source('Primary', 'u', 'p')
            {'Resolver', sensor('Resolver'), [parameters, angle], {'L1', 'p', 'L2', 'ground', 'L3', 'r', 'L4', 'mground', ...
                'R1', 'x', 'R2', 'ground', 'R3', 'y', 'R4', 'ground'}}
            T.resistor('LoadX', 'x', 'ground', 1e3); T.resistor('LoadY', 'y', 'ground', 1e3)
            T.voltage_sensor('VoltageX', 'x', 'y1'); T.voltage_sensor('VoltageY', 'y', 'y2')}];
    case 'R3'
        blocks = [blocks; {{'Encoder', sensor('Incremental Shaft~Encoder'), {'NPulse', '2', 'Vm', '5', 'angle0_unit', 'rad', 'angle0', '0.3'}, ...
                {'L1', 'r', 'L2', 'mground', 'R1', 'a', 'R2', 'b', 'R3', 'z', 'R4', 'ground'}}
            T.voltage_sensor('VoltageA', 'a', 'y1'); T.voltage_sensor('VoltageB', 'b', 'y2'); T.voltage_sensor('VoltageZ', 'z', 'y3')}];
    case 'R4'
        blocks = [blocks; {{'Inductive', sensor('Inductive Rotor~Position Sensor'), [{'N', '2', 'K', '0.1', ...
                'sensor_output', 'ee.enum.rotarysensors.output.decoded_ps'}, angle], {'L1', 'r', 'L2', 'mground', 'R1', 'y1@rad'}}
            {'Hall', sensor('Hall-Effect Rotary~Encoder'), [{'Ax', '2.5', 'Ay', '2.4', 'Vx0', '0.1', 'Vy0', '-0.05', 'beta', '5'}, angle], ...
                {'L1', 'r', 'L2', 'mground', 'R1', 'yp', 'R2', 'ground', 'R3', 'xp', 'R4', 'ground'}}
            T.voltage_sensor('VoltageY', 'yp', 'y2'); T.voltage_sensor('VoltageX', 'xp', 'y3')}];
end
end

% 주변 온도원과 그 앞의 열저항.
function blocks = ambient(label, node, resistance, temperature_K)
F = 'fl_lib/Thermal/';
blocks = {{[label 'Ambient'], [F 'Thermal Sources/Temperature Source'], {'temperature_unit', 'K', 'temperature', num2str(temperature_K, 17)}, {'L1', [label 'air']}}
    {[label 'Loss'], [F 'Thermal Elements/Thermal Resistance'], {'resistance_unit', 'K/W', 'resistance', num2str(resistance, 17)}, {'L1', node, 'R1', [label 'air']}}};
end

function block = temperature_sensor(node, output)
block = {'Temperature', 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor', {}, {'L1', node, 'R1', 'tground', 'R2', [output '@K']}};
end

function block = heater(node, heat_W)
block = {'Heater', 'fl_lib/Thermal/Thermal Sources/Heat Flow Rate Source', {'heat_flow_unit', 'W', 'heat_flow', num2str(heat_W, 17)}, {'L1', node, 'R1', 'tground'}};
end

function block = thermal_reference()
block = {'ThermalReference', 'fl_lib/Thermal/Thermal Elements/Thermal Reference', {}, {'L1', 'tground'}};
end

function parameters = initial_temperature(value_K)
parameters = {'T_unit', 'K', 'T_specify', 'on', 'T_priority', 'High', 'T', num2str(value_K, 17)};
end

function block = current_supply(node, current_A)
block = {'Source', 'fl_lib/Electrical/Electrical Sources/DC Current Source', {'i0', num2str(current_A, 17)}, {'L1', node, 'R1', 'ground'}};
end

function blocks = electrothermal_blocks(T, name)
switch name
    case 'T1'
        blocks = [{current_supply('p', 5e-3)
            {'Thermistor', sensor('Thermistor'), initial_temperature(298.15), {'L1', 'h', 'L2', 'p', 'R1', 'ground'}}
            T.voltage_sensor('Voltage', 'p', 'y1'); temperature_sensor('h', 'y2'); thermal_reference()}; ambient('T', 'h', 1 / 0.75e-3, 298.15)];
    case 'T2'
        rtd = {'paramType', 'ee.enum.thermistor.ptcParam.RTD'};
        blocks = [{T.dc_voltage('Source1', 's1', 10); T.current_sensor('Current1', 's1', 'p1', 'y1')
            {'PTC', sensor('PTC Thermistor'), initial_temperature(298.15), {'L1', 'h1', 'L2', 'p1', 'R1', 'ground'}}
            T.dc_voltage('Source2', 's2', 1); T.current_sensor('Current2', 's2', 'p2', 'y2')
            {'RTD', sensor('PTC Thermistor'), [rtd, initial_temperature(250)], {'L1', 'h2', 'L2', 'p2', 'R1', 'ground'}}}
            ambient('A', 'h1', 1 / 0.75e-3, 298.15); ambient('B', 'h2', 1 / 0.75e-3, 250)];
    case 'T3'
        % NIST ITS-90 K형 (0~1372 °C) 계수 [mV]. fixture와 같다.
        polynomial = ['[-0.176004136860e-1, 0.389212049750e-1, 0.185587700320e-4, -0.994575928740e-7, 0.318409457190e-9, ' ...
            '-0.560728448890e-12, 0.560750590590e-15, -0.320207200030e-18, 0.971511471520e-22, -0.121047212750e-25]'];
        couple = {'thermocouple_type', '2', 'Cvec', polynomial, 'Avec', '[0.118597600000, -0.118343200000e-3, 0.126968600000e3]', ...
            'T0_unit', 'K', 'T0', '273.15', 'init_temp_unit', 'K', 'init_temp', '298.15'};
        blocks = {heater('h', 0.01); thermal_reference(); {'Thermocouple', sensor('Thermocouple'), couple, {'L1', 'p', 'L2', 'ground', 'R1', 'h'}}
            T.resistor('Load', 'p', 'ground', 1e3); T.voltage_sensor('Voltage', 'p', 'y1')};
    case 'T4'
        blocks = {current_supply('p', 2); {'Peltier', sensor('Peltier Device'), {}, {'L1', 'p', 'L2', 'ground', 'R1', 'cold', 'R2', 'hot'}}
            {'Mass', 'fl_lib/Thermal/Thermal Elements/Thermal Mass', [{'mass', '0.05', 'sp_heat_unit', 'J/(kg*K)', 'sp_heat', '1'}, ...
                initial_temperature(300)], {'L1', 'cold'}}
            {'Sink', 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature_unit', 'K', 'temperature', '300'}, {'L1', 'hot'}}
            thermal_reference(); T.voltage_sensor('Voltage', 'p', 'y1'); temperature_sensor('cold', 'y2')};
    case 'T5'
        blocks = {T.dc_voltage('Supply', 's', 5); T.resistor('Series', 's', 'g', 100); T.sine_signal('Strain', 'e', 1e-3, 0, 1, 0)
            {'Gauge', sensor('Strain Gauge'), {}, {'L1', 'e', 'R1', 'g', 'R2', 'ground'}}; T.voltage_sensor('Voltage', 'g', 'y1')};
end
end

function blocks = thermal_blocks(T, name)
P = 'ee_lib/Passive/Thermal/';
W = 'ee_lib/Passive/Transformers/';
if strcmp(name, 'H1')
    initial = [T.high_target('iL1', 0), T.high_target('iL2', 0)];
    blocks = {T.sine_signal('Signal', 'u', 100, 0, 50, 0); T.voltage_source('Source', 'u', 'p')
        {'Transformer', [W 'Mutual Inductor'], initial, {'L1', 'p', 'L2', 'ground', 'R1', 's', 'R2', 'ground'}}
        T.resistor('Load', 's', 'ground', 10); T.voltage_sensor('Voltage', 's', 'y1')};
    return
elseif strcmp(name, 'H2')
    initial = [T.high_target('i1', 0), T.high_target('i2', 0), T.high_target('i3', 0)];
    values = {'L1', '1e-3', 'L2', '2e-3', 'L3', '0.5e-3', 'K12', '0.9', 'K13', '0.8', 'K23', '0.7'};
    blocks = {T.sine_signal('Signal', 'u', 5, 0, 1000, 0); T.voltage_source('Source', 'u', 'v'); T.resistor('Series', 'v', 'p', 1)
        {'Transformer', [W 'Three-Winding Mutual~Inductor'], [values, initial], ...
            {'L1', 'p', 'L2', 'ground', 'R1', 's', 'R2', 'ground', 'R3', 't', 'R4', 'ground'}}
        T.resistor('Load2', 's', 'ground', 5); T.resistor('Load3', 't', 'ground', 2)
        T.voltage_sensor('Voltage2', 's', 'y1'); T.voltage_sensor('Voltage3', 't', 'y2')};
    return
end
air = @(node) {'Ambient', 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature_unit', 'K', 'temperature', '298.15'}, {'L1', node}};
chain = {'Tvec_unit', 'K', 'Tvec_specify', 'on', 'Tvec_priority', 'High', 'Tvec'};
switch name
    case 'H3'
        blocks = {heater('a', 100); {'Model', [P 'Cauer Thermal Model'], [chain, {'298.15 * [1, 1, 1, 1]'}], {'L1', 'a', 'R1', 'b'}}; air('b')};
    case 'H4'
        blocks = {heater('a', 100); {'Model', [P 'Foster Thermal Model'], [{'steadyState', 'simscape.enum.onoff.off'}, chain, {'298.15 * [1, 1, 1, 1]'}], {'L1', 'a', 'R1', 'b'}}; air('b')};
    otherwise
        initial = {'T_hs_unit', 'K', 'T_hs_specify', 'on', 'T_hs_priority', 'High', 'T_hs', '298.15'};
        fin = 'ee.enum.passive.thermal.heatsinkParam.';
        parameters = initial;
        ports = {'L1', 'b', 'R1', 'a'};
        extra = {};
        if strcmp(name, 'H6')
            parameters = [{'parameterization', [fin 'datasheet'], 'convection', 'ee.enum.passive.thermal.heatsinkConvection.specifyFlowSpeed'}, initial];
            ports = {'L1', 'v', 'L2', 'b', 'R1', 'a'};
            extra = {T.sine_signal('Speed', 'v', 3, 0, 1 / 600, 0)};
        elseif strcmp(name, 'H7')
            parameters = [{'parameterization', [fin 'tabulatedFin']}, initial];
        end
        blocks = [{heater('a', 30); {'Model', [P 'Heatsink'], parameters, ports}; air('b')}; extra];
end
blocks = [blocks; {temperature_sensor('a', 'y1'); thermal_reference()}];
end

% 원천 v = V sin(2π 50 t + 위상) → (전류 센서) → 직렬 저항 → 권선. 자기 쪽: N → 자속 센서 → 소자 → 자기 기준점.
function blocks = magnetic_circuit(T, amplitude, phase, series_Ohm, winding, element)
blocks = {T.sine_signal('Signal', 'u', amplitude, 0, 50, phase); T.voltage_source('Source', 'u', 's')
    T.current_sensor('Current', 's', 'x', 'y1'); T.resistor('Series', 'x', 'p', series_Ohm)
    {'Winding', 'ee_lib/Passive/Winding', winding, {'L1', 'p', 'L2', 'ground', 'R1', 'north', 'R2', 'south'}}
    {'Flux', 'fl_lib/Magnetic/Magnetic Sensors/Flux Sensor', {}, {'L1', 'north', 'R1', 'y2', 'R2', 'm'}}; element
    {'MagneticReference', 'fl_lib/Magnetic/Magnetic Elements/Magnetic Reference', {}, {'L1', 'south'}}};
end

function blocks = winding_blocks(T, name)
core = {'Core', 'fl_lib/Magnetic/Magnetic Elements/Fundamental Reluctance', {'R', '1e6'}, {'L1', 'm', 'R1', 'south'}};
if strcmp(name, 'W1')
    winding = T.high_target('phi', 0);
else
    winding = [{'Nw', '20', 'Rw', '0.5', 'Rl', 'inf', 'Gw', '0.01'}, T.high_target('phi', 1e-5)];
end
blocks = magnetic_circuit(T, 1, 0, 1, winding, core);
end

function blocks = magnetic_blocks(T, name)
ports = {'L1', 'm', 'R1', 'south'};
% 블록은 권선 저항 0을 받지 않는다. 직렬 저항 0.05 Ω의 1e-10배 이하인 값을 쓴다.
ideal = {'Nw', '10', 'Rw', '1e-12', 'Rl', 'inf'};
if name(1) == 'R'
    parameters = struct('R1', {{'parameterization_option', '3'}}, 'R2', {{'parameterization_option', '1', 'mur', '5000'}}, ...
        'R3', {{'parameterization_option', '2', 'mur_unsat', '5000', 'B_sat', '1.5'}});
    voltages = struct('R1', 0.07, 'R2', 0.07, 'R3', 0.08);
    element = {'Element', 'ee_lib/Passive/Nonlinear Reluctance', parameters.(name), ports};
    blocks = magnetic_circuit(T, voltages.(name), pi / 2, 0.05, [ideal, T.high_target('phi', 0)], element);
else
    parameters = struct('E1', {{}}, 'E2', {{'g', '0.1', 'r', '1e3', 'p', '1e-7'}});
    element = {'Element', 'ee_lib/Passive/Eddy Current', [parameters.(name), T.high_target('phi_L', 0)], ports};
    blocks = magnetic_circuit(T, 1, pi / 2, 1, [ideal, T.high_target('i', 0)], element);
end
end

function blocks = gap_blocks(T, name)
values = struct('V1', [30, 1e6, 0], 'D1', [80, 3e5, 0], 'I1', [30, 1e6, 30]).(name);
parameters = [T.high_target('v', values(3)), T.high_target('x', 0)];
if strcmp(name, 'D1')
    parameters = [{'ModelElasticDielectric', 'true', 'epsr', '3', 'E', '1e3'}, parameters];
end
blocks = {T.sine_signal('Signal', 'u', 10, values(1), 100, 0); T.voltage_source('Source', 'u', 's'); T.current_sensor('Current', 's', 'x', 'y1')
    T.resistor('Resistor', 'x', 'p', values(2))
    {'Capacitor', 'ee_lib/Passive/Variable Gap~Capacitor', parameters, {'L1', 'p', 'L2', 'm', 'R1', 'ground', 'R2', 'mground'}}
    mechanical('Mass', [{'mass', '1e-4'}, T.high_target('v', 0)], {'L1', 'm'})
    mechanical('Spring', {'spr_rate', '100'}, {'L1', 'm', 'R1', 'mground'}); mechanical('Damper', {'D', '0.02'}, {'L1', 'm', 'R1', 'mground'})
    mechanical('Wall', {}, {'L1', 'mground'}); mechanical('LinearMotion', {}, {'L1', 'm', 'R1', 'mground', 'R2', 'y2', 'R3', 'y3'})};
end

function blocks = solenoid_blocks(T, name)
initial = {'i_specify', 'on', 'i_priority', 'High', 'i', '0', 'x_unit', 'm', 'x_specify', 'on', 'x_priority', 'High', 'x', '5e-3', ...
    'vel_unit', 'm/s', 'vel_specify', 'on', 'vel_priority', 'High', 'vel', '0'};
if strcmp(name, 'P1')
    amplitude = 50;
    frequency = 5;
    parameters = initial;
    load = {};
else
    amplitude = 30;
    frequency = 10;
    parameters = [{'motionDirection', 'ee.enum.actuators.solenoidDirection.away', 'Mass', '0', 'Xmax_unit', 'mm', 'Xmax', '6'}, initial];
    load = {mechanical('Mass', {'mass', '0.02'}, {'L1', 'r'}); mechanical('Damper', {'D', '2'}, {'L1', 'r', 'R1', 'mground'})};
end
blocks = [{T.sine_signal('Signal', 'u', amplitude / 2, amplitude / 2, frequency, -pi / 2); T.voltage_source('Source', 'u', 's')
    T.current_sensor('Current', 's', 'p', 'y1')
    {'Solenoid', 'ee_lib/Electromechanical/Mechatronic~Actuators/Solenoid', parameters, {'L1', 'p', 'L2', 'r', 'R1', 'ground', 'R2', 'mground'}}
    mechanical('Wall', {}, {'L1', 'mground'}); mechanical('LinearMotion', {}, {'L1', 'r', 'R1', 'mground', 'R2', 'y2', 'R3', 'y3'})}; load];
end

function blocks = piezo_blocks(T, name)
initial = [T.high_target('x', 0), T.high_target('vel', 0), T.high_target('v', 0)];
kind = 'ee.enum.actuators.datasheetOrMaterialProps.';
if strcmp(name, 'D1')
    values = [100, 500, 2e7];
    parameters = {'param', [kind 'datasheet'], 'paramDyn', [kind 'datasheet'], 'f', '20', 'Qm', '10'};
    load = {mechanical('Mass', {'mass', '0.05'}, {'L1', 'r'})};
else
    values = [150, 1000, 5e7];
    parameters = {'param', [kind 'materials'], 'paramDyn', [kind 'materials'], 'Mass', '5', 'lam', '200'};
    load = {};
end
blocks = [{T.sine_signal('Signal', 'u', values(1), 0, values(2), 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'm', 10)
    T.current_sensor('Current', 'm', 'p', 'y1')
    {'Stack', 'ee_lib/Electromechanical/Mechatronic~Actuators/Piezo Stack', [parameters, initial], {'L1', 'p', 'L2', 'r', 'R1', 'ground', 'R2', 'mground'}}
    mechanical('Spring', {'spr_rate', num2str(values(3), 17)}, {'L1', 'r', 'R1', 'mground'}); mechanical('Wall', {}, {'L1', 'mground'})
    mechanical('LinearMotion', {}, {'L1', 'r', 'R1', 'mground', 'R2', 'y2', 'R3', 'y3'})}; load];
end

function blocks = bender_blocks(T, name)
kind = 'ee.enum.actuators.piezoBenderParameterization.';
bender = 'ee_lib/Electromechanical/Mechatronic~Actuators/Piezo Bender';
walls = {mechanical('Wall', {}, {'L1', 'mground'}); mechanical('RotaryWall', {}, {'L1', 'rground'})};
if strcmp(name, 'B1')
    source = [180, 200, 2e3];
    parameters = {'numElements', '3', 'dyn_param', [kind 'datasheet'], 'bk', '1e-5', 'bm', '20'};
    ports = {'L1', 'mground', 'L2', 'rground', 'L3', 'p', 'R1', 'rt', 'R3', 'ground'};
    motion = mechanical('LinearMotion', {}, {'L1', 'rt', 'R1', 'mground', 'R2', 'y2', 'R3', 'y3'});
else
    source = [100, 500, 1e3];
    parameters = {'numElements', '2', 'parameterization', [kind 'material'], 'dyn_param', [kind 'material'], 'bk', '2e-5', 'bm', '0'};
    ports = {'L1', 'mground', 'L3', 'p', 'R1', 'mground', 'R2', 'rr', 'R3', 'ground'};
    motion = mechanical('RotaryMotion', {}, {'L1', 'rr', 'R1', 'rground', 'R2', 'y2', 'R3', 'y3'});
end
blocks = [{T.sine_signal('Signal', 'u', source(1), 0, source(2), 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'm', source(3))
    T.current_sensor('Current', 'm', 'p', 'y1'); {'Bender', bender, parameters, ports}; motion}; walls];
end

% 축 r → 토크 센서 → 감쇠기 (부하) → 기계 기준점. 출력 [토크, 속도, 각].
function blocks = shaft_load(damping)
blocks = {mechanical('Torque', {}, {'L1', 'r', 'R1', 'l', 'R2', 'y1'}); mechanical('RotaryDamper', {'D', num2str(damping, 17)}, {'L1', 'l', 'R1', 'mground'})
    mechanical('RotaryMotion', {}, {'L1', 'l', 'R1', 'mground', 'R2', 'y2', 'R3', 'y3'}); mechanical('RotaryWall', {}, {'L1', 'mground'})};
end

function blocks = turbine_blocks(T, name)
library = 'ee_lib/Electromechanical/Wind Turbine~(Mechanical)';
% fixture의 표: 블록 기본 표의 첫 행과 90° 행 (−0.01) 사이를 β로 선형 보간한 값이다.
defaults = T.default_value(library, 'Cp_TLU');
first_row = ['subsref(' defaults ', struct(''type'', ''()'', ''subs'', {{1, '':''}}))'];
table = [first_row ' + [0; 3; 5; 10; 20; 90] / 90 .* (-0.01 - ' first_row ')'];
parameters = {'R_rotor', '40', 'Cp_TLU', table};
speed = @(value) {'w_specify', 'on', 'w_priority', 'High', 'w', value, 'w_unit', 'rad/s'};
if strcmp(name, 'W1')
    parameters = [parameters, {'lam', '2e4'}];
    rotor = {mechanical('Inertia', [{'inertia', '3e6'}, speed('1.2')], {'L1', 'r'})};
    damping = 2.5e6;
else
    parameters = [parameters, {'includeInertia', 'true', 'J', '2e6'}, speed('0.8')];
    rotor = {};
    damping = 1.8e6;
end
pitch = T.sine_signal('Pitch', 'b', 4, 4, 0.1, 0);
pitch{3} = [{'amplitude_unit', 'deg', 'bias_unit', 'deg'}, pitch{3}];
blocks = [{T.sine_signal('Wind', 'v', 3, 11, 0.05, 0); pitch
    {'Turbine', library, parameters, {'L1', 'v', 'L2', 'b', 'R1', 'r'}}}; rotor; shaft_load(damping)];
end

function blocks = machine_blocks(T, name)
base = {'SRated', '1e5', 'FRated', '50', 'nPolePairs', '2', 'torque_factor', '2'};
generator = {'power_sign', '-1'};
switch name
    case 'G1'
        parameters = [base, generator, {'inertia_option', '2', 'H', '1', 'damper_option', '2', 'pu_D', '0.01', 'initialization_option', '2', 'fElectrical0', '50'}];
        power = [2e4, 5e4];
        damping = 3;
    case 'M1'
        parameters = [base, {'power_sign', '1', 'inputUnit', 'ee.enum.unit.pu', 'inertia_option', '1', 'J', '5', 'damper_option', '1', 'D', '0.1', ...
            'initialization_option', '1', 'fMechanical0', '20'}];
        power = [0.1, -0.4];
        damping = 2;
    case 'L1'
        parameters = [base, generator, {'inertia_option', '2', 'H', '0.5', 'damper_option', '2', 'pu_D', '0.01', 'initialization_option', '1', 'fMechanical0', '2'}];
        power = [0, 8e4];
        damping = 4;
end
blocks = [{T.sine_signal('Power', 'q', power(1), power(2), 0.5, 0)
    {'Machine', 'ee_lib/Electromechanical/Mechanical/Machine Mechanical~Power', parameters, {'L1', 'q', 'R1', 'r', 'R2', 'mground'}}}; shaft_load(damping)];
end
