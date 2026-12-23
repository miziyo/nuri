function result = simscape_lib_driveline_couplings(output_folder, selected, tolerance_factor)
% 작업 174 (정확도 감사 5차 ②): Driveline 연결 부품, 체인·벨트·막대·전지·전동기·크랭크, 엔진 부품, 로프와 공기 스프링, 원천과 센서,
% 스프링과 감쇠기 시험 모델을 Simscape Driveline으로 푼다. 사용법은 simscape_lib_driveline_vehicles.m과 같다.
%
% 잡음 원천 (sources_sensors P5~P8)은 난수 열이 달라 시각마다 비교할 수 없으므로 넣지 않았다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   Variable Ratio: L = [r, B], R = [F]. Universal Joint: L = [A, B], R = [F]. Torque Converter: L = [I], R = [T].
%   Flexible Shaft, Rod, Cable: L = [B], R = [F]. Limited-Slip Differential: L = [D], R = [S1, S2]. Transmission: L = [G, B], R = [F].
%   Chain Drive, Belt Drive: L = [A], R = [B]. Belt Pulley, Rope Drum: L = [S], R = [A, B].
%   Motor & Drive: L = [+, Tr, R], R = [−, w, C]. Crankshaft: L = [CrkPos, Spd, CylPwr...], R = [F]. Ignition Trigger: L = [SA, Sw, Cam], R = [Trig].
%   Piston, Piston Engine: L = [T, B], R = [F]. Air Intake: L = [Thr, EngSpd], R = [Pim]. Exhaust: L = [Qeng (벡터)], R = [Texh]. Bearing: L = [B, (하중)].
%   스프링·감쇠기: L = [R], R = [C], 가변형은 L = [K 또는 B, R], R = [C]. 사인 원천: L = [B], R = [F]. 일률 센서: L = [S, R, C], R = [P].

T = simscape_record_tools();
prefix = 'simscape_lib_driveline_';
names = {'couplings_C1', 'couplings_C2', 'couplings_C3', 'couplings_C4', 'couplings_C5', 'couplings_C6', 'couplings_C7', ...
    'couplings_C8', 'drives_K1', 'drives_K2', 'drives_K3', 'drives_K4', 'drives_K5', 'drives_K6', 'drives_K7', 'drives_K8', ...
    'drives_K9', 'drives_K10', 'engine_parts_G1', 'engine_parts_G2', 'engine_parts_G3', 'engine_parts_G4', 'engine_parts_G5', ...
    'engine_parts_G6', 'engine_parts_G7', 'ropes_springs_R1', 'ropes_springs_R2', 'ropes_springs_R3', 'ropes_springs_R4', ...
    'sources_sensors_P1', 'sources_sensors_P2', 'sources_sensors_P3', 'sources_sensors_P4', 'springs_dampers_S1', ...
    'springs_dampers_S2', 'springs_dampers_S3', 'springs_dampers_S4', 'springs_dampers_S5', 'springs_dampers_S6', ...
    'springs_dampers_S7', 'springs_dampers_S8', 'springs_dampers_S9', 'springs_dampers_S10', 'springs_dampers_S11', ...
    'springs_dampers_S12'};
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
name = key(find(key == '_', 1, 'last') + 1:end);
stops = struct('C1', 2, 'C2', 2, 'C3', 3, 'C4', 1, 'C5', 1, 'C6', 2, 'C7', 3, 'C8', 2, 'K1', 2, 'K2', 1, 'K3', 2, 'K4', 0.5, ...
    'K5', 20, 'K6', 0.6, 'K7', 2.05, 'K8', 2, 'K9', 1, 'K10', 2, 'G1', 40, 'G2', 1, 'G3', 3, 'G4', 2, 'G5', 1, 'G6', 1, 'G7', 1.5, ...
    'R1', 0.5, 'R2', 0.5, 'R3', 1, 'R4', 0.5, 'P1', 2, 'P2', 2, 'P3', 2, 'P4', 2, 'S1', 1, 'S2', 2, 'S3', 2, 'S4', 2, 'S5', 2, ...
    'S6', 2, 'S7', 2, 'S8', 2, 'S9', 0.5, 'S10', 0.5, 'S11', 1, 'S12', 2);
builders = struct('C', @coupling_blocks, 'K', @drive_blocks, 'G', @part_blocks, 'R', @rope_blocks, 'P', @source_blocks, 'S', @spring_blocks);
blocks = builders.(name(1))(T, name);
case_data = struct('blocks', {blocks}, 'stop_s', stops.(name), 'steps', 100);
end

function block = part(name, label, parameters, ports)
paths = struct('SpeedSource', 'Mechanical Sources/Ideal Angular Velocity Source', 'TorqueSource', 'Mechanical Sources/Ideal Torque Source', ...
    'ForceSource', 'Mechanical Sources/Ideal Force Source', 'RotaryMotion', 'Mechanical Sensors/Ideal Rotational Motion Sensor', ...
    'LinearMotion', 'Mechanical Sensors/Ideal Translational Motion Sensor', 'TorqueSensor', 'Mechanical Sensors/Ideal Torque Sensor', ...
    'Mass', 'Translational Elements/Mass', 'Damper', 'Translational Elements/Translational Damper', ...
    'Spring', 'Translational Elements/Translational Spring', 'RotarySpring', 'Rotational Elements/Rotational Spring', ...
    'Inertia', 'Rotational Elements/Inertia', 'RotaryDamper', 'Rotational Elements/Rotational Damper');
block = {name, ['fl_lib/Mechanical/' paths.(label)], parameters, ports};
end

function block = wall()
block = {'Wall', 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', {}, {'L1', 'mground'}};
end

function block = rotary_wall()
block = {'RotaryWall', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}};
end

function block = rotary_sensor(node, speed, angle)
block = part(['Rotary' node], 'RotaryMotion', {}, {'L1', node, 'R1', 'rground', 'R2', [speed '@rad/s'], 'R3', [angle '@rad']});
end

function block = linear_sensor(node, speed, position)
block = part(['Linear' node], 'LinearMotion', {}, {'L1', node, 'R1', 'mground', 'R2', [speed '@m/s'], 'R3', [position '@m']});
end

function parameters = start(variable, unit, value)
parameters = {[variable '_unit'], unit, [variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
end

function block = inertia(node, value, speed)
parameters = {'inertia', num2str(value, 17)};
if speed ~= 0
    parameters = [parameters, start('w', 'rad/s', speed)];
end
block = part(['Inertia' node], 'Inertia', parameters, {'L1', node});
end

function block = mass(node, value, speed)
parameters = {'mass', num2str(value, 17)};
if speed ~= 0
    parameters = [parameters, start('v', 'm/s', speed)];
end
block = part(['Mass' node], 'Mass', parameters, {'L1', node});
end

function block = rotary_damper(node, value)
block = part(['RotaryDamper' node], 'RotaryDamper', {'D', num2str(value, 17)}, {'L1', node, 'R1', 'rground'});
end

function block = damper(node, value)
block = part(['Damper' node], 'Damper', {'D', num2str(value, 17)}, {'L1', node, 'R1', 'mground'});
end

function block = spring(node, value)
block = part(['Spring' node], 'Spring', {'spr_rate', num2str(value, 17)}, {'L1', node, 'R1', 'mground'});
end

function block = torque(node, signal)
block = part(['Torque' node], 'TorqueSource', {}, {'L1', node, 'R1', signal, 'R2', 'rground'});
end

function block = force(node, signal)
block = part(['Force' node], 'ForceSource', {}, {'L1', node, 'R1', signal, 'R2', 'mground'});
end

function block = speed_source(node, signal)
block = part(['Speed' node], 'SpeedSource', {}, {'L1', node, 'R1', signal, 'R2', 'rground'});
end

function blocks = coupling_blocks(T, name)
C = 'sdl_lib/Couplings & Drives/';
switch name
    case 'C1'
        blocks = {rotary_sensor('b', 'y1', 'y2'); rotary_sensor('f', 'y3', 'y4'); T.sine_signal('Ratio', 'r', 0.5, 2, 1 / (2 * pi), 0)
            {'Transmission', [C 'Variable Ratio~Transmission'], {'kp', '1e3', 'kv', '1'}, {'L1', 'r', 'L2', 'b', 'R1', 'f'}}
            T.constant_signal('Command', 'u', 1); torque('b', 'u'); inertia('b', 0.01, 0); inertia('f', 0.05, 0); rotary_damper('f', 0.02)};
    case 'C2'
        blocks = {rotary_sensor('f', 'y1', 'y2'); T.constant_signal('Bend', 'a', 0.4); T.constant_signal('Command', 'u', 10); speed_source('b', 'u')
            {'Joint', [C 'Universal Joint'], {'compliance', 'true', 'k', '1e3', 'b', '1'}, {'L1', 'a', 'L2', 'b', 'R1', 'f'}}
            inertia('f', 0.01, 0); rotary_damper('f', 0.001)};
    case {'C3', 'C6'}
        if strcmp(name, 'C3')
            values = {'coast_mode_modeling', 'sdl.enum.torqueConverterContinuousTwomode.continuous', 'n_vector', '[0, 0.5, 0.8, 0.9, 1, 1.1]', ...
                'trq_vector', '[2.2, 1.6, 1.1, 1, 1, 1]', 'cf_vector', '[12, 12.5, 14, 17, 30, 30]', ...
                'extrap_method', 'simscape.enum.extrapolation.nearest'};
            speed = 0;
            load = 0.05;
        else
            values = {'delta_w', '50'};
            speed = 130;
            load = 0.5;
        end
        blocks = {rotary_sensor('t', 'y1', 'y2'); T.constant_signal('Command', 'u', 100); speed_source('s', 'u')
            part('TorqueSensor', 'TorqueSensor', {}, {'L1', 's', 'R1', 'i', 'R2', 'y3@N*m'})
            {'Converter', [C 'Torque Converter'], values, {'L1', 'i', 'R1', 't'}}; inertia('t', 0.5, speed); rotary_damper('t', load)};
    case 'C4'
        % 블록은 감쇠비를 받는다. 막대와 같은 식 (요소 감쇠 = 2 ζ √(k J/2))으로 요소 감쇠 N c = 0.15에 맞춘 값이다.
        ratio = num2str(3 * 0.05 / (2 * sqrt(200 * 0.02 / 2)), 17);
        blocks = {rotary_sensor('f', 'y1', 'y2'); T.constant_signal('Command', 'u', 1); torque('b', 'u')
            {'Shaft', [C 'Flexible Shaft'], {'n_segments', '3', 'shaft_stiffness', '200', 'shaft_inertia', '0.02', 'damping_ratio', ratio}, ...
                {'L1', 'b', 'R1', 'f'}}; inertia('f', 0.01, 0)};
    case 'C5'
        blocks = {rotary_sensor('s1', 'y1', 'y2'); rotary_sensor('s2', 'y3', 'y4'); T.constant_signal('Command', 'u', 50); torque('d', 'u')
            {'Differential', 'sdl_lib/Gears/Limited-Slip~Differential', {}, {'L1', 'd', 'R1', 's1', 'R2', 's2'}}
            inertia('d', 0.01, 0); inertia('s1', 0.5, 0); inertia('s2', 0.5, 0); rotary_damper('s1', 0.1); rotary_damper('s2', 5)};
    case 'C7'
        add = @(label, first, second, out) {label, 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', first, 'L2', second, 'R1', out}};
        blocks = {rotary_sensor('f', 'y1', 'y2'); T.constant_signal('Command', 'u', 1000 * pi / 30); speed_source('s', 'u')
            part('TorqueSensor', 'TorqueSensor', {}, {'L1', 's', 'R1', 'b', 'R2', 'y3@N*m'})
            T.step_signal('Gear1', 'g1', 1.005, 1, 2); T.step_signal('Gear2', 'g2', 2.005, 0, -2); T.step_signal('Gear3', 'g3', 2.505, 0, -1)
            add('Sum1', 'g1', 'g2', 'g12'); add('Sum2', 'g12', 'g3', 'g')
            {'Transmission', 'sdl_lib/Gears/Transmission', {}, {'L1', 'g', 'L2', 'b', 'R1', 'f'}}; inertia('f', 1, 0); rotary_damper('f', 0.1)};
    case 'C8'
        values = {'friction_model', 'sdl.enum.transmissionFriction.constant', 'efficiency', '0.95', 'mu_visc', '[0.01, 0.02]'};
        blocks = {rotary_sensor('b', 'y1', 'y2'); rotary_sensor('f', 'y3', 'y4'); T.sine_signal('Command', 'u', 20, 0, 1, 0); torque('b', 'u')
            inertia('b', 0.1, 0); T.constant_signal('Gear', 'g', 1)
            {'Transmission', 'sdl_lib/Gears/Transmission', values, {'L1', 'g', 'L2', 'b', 'R1', 'f'}}; inertia('f', 1, 0); rotary_damper('f', 1)};
end
blocks = [blocks; {rotary_wall()}];
end

function blocks = drive_blocks(T, name)
C = 'sdl_lib/Couplings & Drives/';
E = 'sdl_lib/Engines & Motors/';
switch name
    case {'K1', 'K2'}
        model = struct('K1', 'ideal', 'K2', 'flexible').(name);
        blocks = {rotary_sensor('a', 'y1', 'y2'); rotary_sensor('b', 'y3', 'y4'); T.constant_signal('Command', 'u', 2); torque('a', 'u')
            {'Chain', [C 'Chain Drive'], {'chain_model', ['sdl.enum.chain_model.' model]}, {'L1', 'a', 'R1', 'b'}}
            inertia('a', 0.01, 0); inertia('b', 0.02, 0); rotary_damper('b', 0.05); rotary_wall()};
    case 'K3'
        on = 'sdl.enum.model_inertia.on';
        blocks = {rotary_sensor('a', 'y1', 'y2'); rotary_sensor('b', 'y3', 'y4'); T.constant_signal('Command', 'u', 1); torque('a', 'u'); rotary_wall()
            {'Belt', [C 'Belt Drive'], {'drive_type', 'sdl.enum.wrap_configuration.crossed', 'model_inertia_A', on, 'model_inertia_B', on}, {'L1', 'a', 'R1', 'b'}}};
    case 'K4'
        blocks = {linear_sensor('f', 'y1', 'y2'); T.constant_signal('Command', 'u', 100); force('b', 'u'); wall()
            {'Rod', [C 'Rod'], {'stiffness', '1e4', 'mass', '2', 'damping_ratio', '0.05', 'n_segments', '3'}, {'L1', 'b', 'R1', 'f'}}};
    case 'K5'
        values = [{'prm_AH', 'sdl.enum.InfiniteFinite.Finite', 'AH', '0.01', 'AH1', '0.005'}, start('charge', 'A*hr', 0.01)];
        blocks = {T.voltage_sensor('Voltage', 'p', 'y1'); {'Battery', 'sdl_lib/Sources/Battery~(System-Level)', values, {'L1', 'p', 'R1', 'ground'}}
            T.current_sensor('Current', 'p', 'q', 'y2'); T.resistor('Load', 'q', 'ground', 1)};
    case 'K6'
        blocks = {T.dc_voltage('Source', 's', 300); T.current_sensor('Current', 's', 'p', 'y2'); T.constant_signal('Request', 'u', 100)
            {'Motor', [E 'Motor & Drive'], {'eff', '90'}, {'L1', 'p', 'L2', 'u', 'L3', 'r', 'R1', 'ground', 'R2', 'y1@rad/s', 'R3', 'rground'}}
            inertia('r', 0.05, 0); rotary_damper('r', 0.01); rotary_wall()};
    case 'K7'
        blocks = {T.constant_signal('Power', 'u', 250)
            {'Crank', [E 'Engine Subcomponents/Crankshaft'], {'numCyls', 'sdl.enum.engineNumCylinders.Four'}, ...
                {'L1', 'y1@deg', 'L2', 'y2@rad/s', 'L3', 'u', 'L4', 'u', 'L5', 'u', 'L6', 'u', 'R1', 'f'}}
            inertia('f', 0.1, 10); rotary_damper('f', 0.01); rotary_wall()};
    case {'K8', 'K9', 'K10'}
        flat = {'belt_type', 'sdl.enum.belt_type.flat'};
        pulley = @(values) {'Pulley', [C 'Belt Pulley'], values, {'L1', 's', 'R1', 'a', 'R2', 'b'}};
        switch name
            case 'K8'
                blocks = {rotary_sensor('s', 'y1', 'y2'); linear_sensor('a', 'y3', 'y4'); linear_sensor('b', 'y5', 'y6')
                    T.constant_signal('Command', 'u', 1); torque('s', 'u'); inertia('s', 0.01, 0); pulley({})
                    mass('a', 1, 0); mass('b', 2, 0); spring('a', 100); spring('b', 100)};
            case 'K9'
                blocks = {linear_sensor('a', 'y1', 'y2'); linear_sensor('b', 'y3', 'y4'); T.constant_signal('Command', 'u', 10); speed_source('s', 'u')
                    pulley([flat, {'friction_model', 'sdl.enum.PulleyModel.Continuous', 'v_thr', '0.1'}]); T.constant_signal('Pull', 'q', 100)
                    mass('a', 1, 0); mass('b', 1, 0); damper('a', 50); damper('b', 10); force('a', 'q'); force('b', 'q')};
            case 'K10'
                blocks = {rotary_sensor('s', 'y1', 'y2'); linear_sensor('a', 'y3', 'y4'); linear_sensor('b', 'y5', 'y6')
                    T.sine_signal('Command', 'u', 5, 0, 1, 0); torque('s', 'u'); inertia('s', 0.01, 0); pulley(flat); T.constant_signal('Pull', 'q', 10)
                    mass('a', 1, 0); mass('b', 1, 0); damper('a', 50); damper('b', 10); force('a', 'q'); force('b', 'q')};
        end
        blocks = [blocks; {wall(); rotary_wall()}];
end
end

function blocks = part_blocks(T, name)
E = 'sdl_lib/Engines & Motors/';
S = [E 'Engine Subcomponents/'];
advance = T.constant_signal('Advance', 'a', 30);
advance{3} = [{'constant_unit', 'deg'}, advance{3}];
four = {'numCyls', 'sdl.enum.engineNumCylinders.Four'};
% 물리 신호만 있는 모델 (G1, G7)은 풀이기 설정을 이을 회로가 없다. 1 V 전압 센서에 이득을 곱해 입력 신호를 만든다.
idle = {T.dc_voltage('Idle', 'n', 1); T.resistor('IdleLoad', 'n', 'ground', 1); T.voltage_sensor('IdleSensor', 'n', 'one')};
scaled = @(label, out, value, unit) {label, 'fl_lib/Physical Signals/Functions/PS Gain', {'gain_unit', unit, 'gain', value}, {'L1', 'one', 'R1', out}};
switch name
    case 'G1'
        blocks = [idle; {scaled('Heat', 'q', '[20000, 10000]', 'W/V')
            {'Exhaust', [S 'Exhaust Manifold~Thermal'], {'numPorts', '2'}, {'L1', 'q', 'R1', 'y1@K'}}}];
    case 'G2'
        blocks = {T.constant_signal('Command', 'u', 100); speed_source('f', 'u'); T.constant_signal('Power', 'p', 0); advance
            {'Crank', [S 'Crankshaft'], four, {'L1', 'cam', 'L3', 'p', 'L4', 'p', 'L5', 'p', 'L6', 'p', 'R1', 'f'}}; T.step_signal('Switch', 'k', 0.755, 1, 0)
            {'Ignition', [S 'Ignition Trigger'], four, {'L1', 'a', 'L2', 'k', 'L3', 'cam', 'R1', 'y1'}}; rotary_wall()};
    case 'G3'
        blocks = {rotary_sensor('a', 'y1', 'y2'); inertia('a', 0.001, 200); rotary_wall()
            {'Bearing', 'sdl_lib/Couplings & Drives/Bearing', {'load', '500', 'frictionType', 'foundation.enum.constant_variable.variable'}, {'L1', 'a'}}};
    case 'G4'
        blocks = {rotary_sensor('a', 'y1', 'y2'); inertia('a', 1, 100); T.constant_signal('Load', 'f', 2000); rotary_wall()
            {'Bearing', 'sdl_lib/Couplings & Drives/Bearing', {'bearingType', 'sdl.enum.bearingType.Journal', 'loadType', ...
                'foundation.enum.constant_variable.variable'}, {'L1', 'a', 'L2', 'f'}}};
    case 'G5'
        blocks = {rotary_sensor('f', 'y1', 'y2'); T.constant_signal('Throttle', 'u', 1); rotary_wall()
            {'Piston', [E 'Piston'], {'mu_visc', '0'}, {'L1', 'u', 'L2', 'rground', 'R1', 'f'}}; inertia('f', 0.5, 100); rotary_damper('f', 0.5)};
    case 'G6'
        blocks = {rotary_sensor('f', 'y1', 'y2'); T.constant_signal('Throttle', 'u', 0.5); rotary_wall()
            {'Engine', [E 'Piston Engine'], {'mu_visc', '[0, 0.01]'}, {'L1', 'u', 'L2', 'rground', 'R1', 'f'}}; inertia('f', 1, 100); rotary_damper('f', 0.2)};
    case 'G7'
        blocks = [idle; {T.step_signal('Throttle', 'u', 0.5, 0.1, 0.6); scaled('Speed', 'w', '300', 'rad/(s*V)')
            {'Intake', [S 'Air Intake'], start('Pim', 'Pa', 101325), {'L1', 'u', 'L2', 'w', 'R1', 'y1@Pa'}}}];
end
end

function blocks = rope_blocks(~, name)
C = 'sdl_lib/Couplings & Drives/';
switch name
    case 'R1'
        % 질량 모델을 꺼도 블록은 질량 매개변수 (기본 1 kg)의 절반을 몸체 끝에 붙인다. 시험 모델은 질량 없는 케이블이라 1e-9 kg으로 둔다.
        values = [{'mass', '1e-9', 'stiffness', '1e4', 'damping', '0', 'model_slack', 'true', 'slack_model', 'sdl.enum.SlackBoundary.fullundamped'}, start('s', 'm', -0.05)];
        blocks = {linear_sensor('a', 'y1', 'y2'); mass('a', 1, 1); {'Cable', [C 'Cable'], values, {'L1', 'a', 'R1', 'mground'}}; wall()};
    case 'R2'
        values = {'b_drum', '0.01', 'model_inertia', 'sdl.enum.model_inertia.on', 'inertia', '0.02', 'initial_velocity', '5'};
        blocks = {rotary_sensor('s', 'y1', 'y2'); linear_sensor('a', 'y3', 'y4'); linear_sensor('b', 'y5', 'y6')
            {'Drum', [C 'Rope Drum'], values, {'L1', 's', 'R1', 'a', 'R2', 'b'}}; mass('a', 2, 0.5); spring('a', 100); mass('b', 1, -0.5); wall(); rotary_wall()};
    case 'R3'
        blocks = {linear_sensor('a', 'y1', 'y2'); mass('a', 100, 0.5); spring('a', 1e4); wall()
            {'AirSpring', [C 'Air Spring'], start('height', 'm', 0.1), {'L1', 'a', 'R1', 'mground'}}};
    case 'R4'
        values = {'k', '1e3', 'mu_visc', '10', 'model_hardstop', 'sdl.enum.hardStopOffOn.on', 'upper_bound', '0.05', 'lower_bound', '-0.05', ...
            'hardstop_model', 'simscape.enum.hardstop.fulldamped', 'k_endstop', '1e6', 'D_endstop', '1e3'};
        blocks = {linear_sensor('a', 'y1', 'y2'); mass('a', 1, 3); {'Absorber', [C 'Shock Absorber'], values, {'L1', 'a', 'R1', 'mground'}}; wall()};
end
end

% 원천 → 일률 센서 → (결합 부품) → 몸체. 출력 [속도, 위치, 일률].
function blocks = source_blocks(~, name)
S = 'sdl_lib/Sources/Sinusoidal';
wave = @(amplitude, bias, frequency, phase) {'amplitude', amplitude, 'offset', bias, 'frequency', frequency, 'phase_shift_unit', 'rad', 'phase_shift', phase};
rotary = wave('0.5', '0.1', '2', '0.3');
linear = wave('20', '5', '1.5', '-0.4');
power = 'sdl_lib/Sensors/';
switch name
    case 'P1'
        blocks = {rotary_sensor('a', 'y1', 'y2'); {'Source', [S ' Torque~Source'], rotary, {'L1', 'rground', 'R1', 's'}}
            {'Power', [power 'Rotational Power~Sensor'], {}, {'L1', 's', 'L2', 'a', 'L3', 'rground', 'R1', 'y3@W'}}
            inertia('a', 0.02, 0); rotary_damper('a', 0.05); rotary_wall()};
    case 'P2'
        blocks = {linear_sensor('a', 'y1', 'y2'); {'Source', [S ' Force~Source'], linear, {'L1', 'mground', 'R1', 's'}}
            {'Power', [power 'Translational Power~Sensor'], {}, {'L1', 's', 'L2', 'a', 'L3', 'mground', 'R1', 'y3@W'}}
            mass('a', 1, 0); damper('a', 2); spring('a', 50); wall()};
    case 'P3'
        blocks = {rotary_sensor('a', 'y1', 'y2'); {'Source', [S '~Rotational Velocity~Source'], rotary, {'L1', 'rground', 'R1', 's'}}
            {'Power', [power 'Rotational Power~Sensor'], {}, {'L1', 's', 'L2', 'b', 'L3', 'rground', 'R1', 'y3@W'}}
            part('Coupling', 'RotarySpring', {'spr_rate', '20'}, {'L1', 'b', 'R1', 'a'}); inertia('a', 0.01, 0); rotary_damper('a', 0.02); rotary_wall()};
    case 'P4'
        blocks = {linear_sensor('a', 'y1', 'y2'); {'Source', [S '~Translational~Velocity Source'], linear, {'L1', 'mground', 'R1', 's'}}
            {'Power', [power 'Translational Power~Sensor'], {}, {'L1', 's', 'L2', 'b', 'L3', 'mground', 'R1', 'y3@W'}}
            part('Coupling', 'Spring', {'spr_rate', '500'}, {'L1', 'b', 'R1', 'a'}); mass('a', 2, 0); damper('a', 1); wall()};
end
end

function blocks = spring_blocks(T, name)
D = 'sdl_lib/Couplings & Drives/Springs & Dampers/';
table = {'parameterization', 'sdl.enum.polynomialTLU.tlu'};
nearest = {'extrap_method', 'simscape.enum.extrapolation.nearest'};
% 이름: 관성 (질량), 처음 속도, 힘, 덧붙인 스프링, 덧붙인 감쇠기. 회전이면 rotary = true다.
data = struct('S1', [0.01, 5, 0, 0, 0.002], 'S2', [1, 0, 30, 0, 2], 'S3', [0.02, 10, 0, 2, 0], 'S4', [2, 0, 10, 0, 0], 'S5', [0.01, 2, 0, 0, 0], ...
    'S6', [0.5, 1, 0, 0, 0], 'S7', [0.01, 3, 0, 1, 0], 'S8', [1, 1, 0, 100, 0], 'S9', [0.01, 2, 0, 0, 0], 'S10', [0.01, 2, 0, 0, 0], ...
    'S11', [0.01, 5, 0, 0, 0.002], 'S12', [2, 0, 10, 100, 0]).(name);
rotary = any(strcmp(name, {'S1', 'S3', 'S5', 'S7', 'S9', 'S10', 'S11'}));
if rotary
    ground = 'rground';
    blocks = {rotary_sensor('a', 'y1', 'y2'); inertia('a', data(1), data(2)); rotary_wall()};
else
    ground = 'mground';
    blocks = {linear_sensor('a', 'y1', 'y2'); mass('a', data(1), data(2)); wall()};
end
if data(3) > 0
    blocks = [blocks; {T.constant_signal('Command', 'u', data(3)); force('a', 'u')}];
end
if data(4) > 0
    if rotary
        blocks = [blocks; {part('Extra', 'RotarySpring', {'spr_rate', num2str(data(4), 17)}, {'L1', 'a', 'R1', ground})}];
    else
        blocks = [blocks; {spring('a', data(4))}];
    end
end
if data(5) > 0
    if rotary
        blocks = [blocks; {rotary_damper('a', data(5))}];
    else
        blocks = [blocks; {damper('a', data(5))}];
    end
end
ports = {'L1', 'a', 'R1', ground};
variable = {'L1', 'k', 'L2', 'a', 'R1', ground};
switch name
    case 'S1'
        test = {'Test', [D 'Nonlinear Rotational~Spring'], [table, {'deformation_vector', '[-0.2, -0.1, 0, 0.1, 0.2]', 'torque_vector', '[-3, -1, 0, 1, 3]'}], ports};
    case 'S2'
        test = {'Test', [D 'Nonlinear~Translational Spring'], [table, nearest, {'deformation_vector', '[-0.1, 0, 0.1]', 'force_vector', '[-50, 0, 50]'}], ports};
    case 'S3'
        test = {'Test', [D 'Nonlinear Rotational~Damper'], [table, {'angular_velocity_vector', '[-10, -5, 0, 5, 10]', 'torque_vector', '[-1, -0.3, 0, 0.3, 1]'}], ports};
    case 'S4'
        test = {'Test', [D 'Nonlinear~Translational Damper'], [table, {'velocity_vector', '[-2, 0, 1, 2]', 'force_vector', '[-20, 0, 5, 20]'}], ports};
    case 'S5'
        test = {'Test', [D 'Variable Rotational~Spring'], {'Kmin', '2'}, variable};
        blocks = [blocks; {T.sine_signal('Signal', 'k', 4, 5, 1, 0)}];
    case 'S6'
        test = {'Test', [D 'Variable~Translational Spring'], {'Kmin', '100'}, variable};
        blocks = [blocks; {T.sine_signal('Signal', 'k', 150, 200, 3 / (2 * pi), 0)}];
    case 'S7'
        test = {'Test', [D 'Variable Rotational~Damper'], {'Bmin', '0.001'}, variable};
        blocks = [blocks; {T.sine_signal('Signal', 'k', 0.02, 0.01, 1, 0)}];
    case 'S8'
        test = {'Test', [D 'Variable~Translational Damper'], {'Bmin', '0.5'}, variable};
        blocks = [blocks; {T.sine_signal('Signal', 'k', 3, 2, 5 / (2 * pi), 0)}];
    case 'S9'
        test = {'Test', 'sdl_lib/Couplings & Drives/Torsional~Spring-Damper', {'k', '100', 'mu_visc', '0.05'}, ports};
    case 'S10'
        test = {'Test', 'sdl_lib/Couplings & Drives/Torsional~Spring-Damper', {'k', '100', 'mu_visc', '0', 'trq_coulomb', '0.3', 'static_kinetic_ratio', '1.1'}, ports};
    case 'S11'
        test = {'Test', [D 'Nonlinear Rotational~Spring'], {'symmetry', 'sdl.enum.symmetry.twoSided'}, ports};
    case 'S12'
        test = {'Test', [D 'Nonlinear~Translational Damper'], {}, ports};
end
blocks = [blocks; {test}];
end
