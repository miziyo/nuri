function result = simscape_lib_driveline_vehicles(output_folder, selected, tolerance_factor)
% 작업 174 (정확도 감사 5차 ①): Driveline 타이어와 차체, 엔진과 프로펠러, 하중 시험 모델을 Simscape Driveline으로 푼다.
% 사용법, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
% 결과: benchmarks/data/simscape_lib_driveline_<묶음>_<사례>.csv.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   Vehicle Body: L = [H, V, W], R = [NR, NF, beta]. Three-Axle: L = [H, V, W], R = [NR, NM, NF, β].
%   Tire (Magic Formula, Friction Parameterized): L = [N, A], R = [S, H]. Tire (Simple): L = [A], R = [H]. Rolling Resistance: L = [N], R = [H].
%   Longitudinal Vehicle: L = [Axle, Brake, PG, Wind], R = [VehSpd]. Road Profile: R = [H, beta].
%   Generic Engine: L = [Thr, B], R = [P, FC, F]. Propeller: L = [R1], R = [R2, C2]. Wind Turbine: L = [V, β], R = [R].
%   Variable Inertia, Variable Mass: L = [신호, 축]. Unbalanced Load: L = [축].
%   이상 원천 (Foundation): L = [R], R = [S, C]. 운동 센서: L = [R], R = [C, 속도, 위치].

T = simscape_record_tools();
prefix = 'simscape_lib_driveline_';
names = {'vehicle_tires_V1', 'vehicle_tires_V2', 'vehicle_tires_V3', 'vehicle_tires_V4', 'vehicle_tires_V5', ...
    'engines_E1', 'engines_E2', 'engines_E3', 'engines_E4', 'loads_L1', 'loads_L2', 'loads_L3', 'loads_L4', 'loads_L5', ...
    'loads_L6', 'loads_L7', 'loads_L8', 'loads_L9'};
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
stops = struct('V1', 10, 'V2', 5, 'V3', 5, 'V4', 5, 'V5', 5, 'E1', 3, 'E2', 5, 'E3', 5, 'E4', 20, ...
    'L1', 3, 'L2', 3, 'L3', 3, 'L4', 1, 'L5', 2, 'L6', 3, 'L7', 3, 'L8', 1, 'L9', 3);
switch name(1)
    case 'V'
        blocks = vehicle_blocks(T, name);
    case 'E'
        blocks = engine_blocks(T, name);
    case 'L'
        blocks = load_blocks(T, name);
end
case_data = struct('blocks', {blocks}, 'stop_s', stops.(name), 'steps', 100);
end

function block = mechanical(name, label, parameters, ports)
paths = struct('SpeedSource', 'Mechanical Sources/Ideal Angular Velocity Source', 'TorqueSource', 'Mechanical Sources/Ideal Torque Source', ...
    'VelocitySource', 'Mechanical Sources/Ideal Translational Velocity Source', 'ForceSource', 'Mechanical Sources/Ideal Force Source', ...
    'RotaryMotion', 'Mechanical Sensors/Ideal Rotational Motion Sensor', 'LinearMotion', 'Mechanical Sensors/Ideal Translational Motion Sensor', ...
    'Mass', 'Translational Elements/Mass', 'Damper', 'Translational Elements/Translational Damper', ...
    'Inertia', 'Rotational Elements/Inertia', 'RotaryDamper', 'Rotational Elements/Rotational Damper');
block = {name, ['fl_lib/Mechanical/' paths.(label)], parameters, ports};
end

function blocks = walls(varargin)
blocks = {};
if any(strcmp(varargin, 'linear'))
    blocks = [blocks; {{'Wall', 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', {}, {'L1', 'mground'}}}];
end
if any(strcmp(varargin, 'rotary'))
    blocks = [blocks; {{'RotaryWall', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}}];
end
end

function block = rotary_sensor(node, speed, angle)
block = mechanical('RotaryMotion', 'RotaryMotion', {}, {'L1', node, 'R1', 'rground', 'R2', [speed '@rad/s'], 'R3', [angle '@rad']});
end

function block = linear_sensor(node, speed, position)
block = mechanical('LinearMotion', 'LinearMotion', {}, {'L1', node, 'R1', 'mground', 'R2', [speed '@m/s'], 'R3', [position '@m']});
end

function parameters = start(variable, unit, value)
parameters = {[variable '_unit'], unit, [variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
end

function blocks = vehicle_blocks(T, name)
V = 'sdl_lib/Tires & Vehicles/';
if strcmp(name, 'V1')
    blocks = [{linear_sensor('h', 'y1', 'y2'); T.constant_signal('Wind', 'w', -5); T.constant_signal('Incline', 'b', 0.05)
        {'Body', [V 'Vehicle Body'], start('v', 'm/s', 30), {'L1', 'h', 'L2', 'y3@m/s', 'L3', 'w', 'R1', 'y4@N', 'R2', 'y5@N', 'R3', 'b'}}}; walls('linear')];
    return
end
speed = num2str(10 / 0.3, 17);
body = start('v', 'm/s', 10);
if strcmp(name, 'V5')
    body = [body, {'model_pitch', 'true'}];
end
blocks = [{rotary_sensor('a', 'y1', 'y2'); linear_sensor('h', 'y3', 'y4'); T.constant_signal('Wind', 'w', 0); T.constant_signal('Incline', 'b', 0)
    {'Body', [V 'Vehicle Body'], body, {'L1', 'h', 'L2', 'y5@m/s', 'L3', 'w', 'R1', 'y6@N', 'R2', 'y7@N', 'R3', 'b'}}
    T.constant_signal('Torque', 'q', 300); mechanical('Drive', 'TorqueSource', {}, {'L1', 'a', 'R1', 'q', 'R2', 'rground'})}; walls('linear', 'rotary')];
magic = {'model_inertia', 'sdl.enum.model_inertia.on', 'inertia', '1', 'initial_velocity_unit', 'rad/s', 'initial_velocity', speed};
switch name
    case {'V3', 'V5'}
        blocks = [blocks; {mechanical('Wheel', 'Inertia', [{'inertia', '1'}, start('w', 'rad/s', 10 / 0.3)], {'L1', 'a'})
            {'Tire', [V 'Tire (Simple)'], {'r_tire', '0.3'}, {'L1', 'a', 'R1', 'h'}}}];
        return
    case 'V4'
        magic = [magic, {'parameterization', 'sdl.enum.magic_tire_model.constant', 'model_compliance', 'sdl.enum.compliance.on', 'stiffness', '1e5', ...
            'damping', '1000', 'model_resistance', 'true', 'coeff', '0.015'}];
end
blocks = [blocks; {T.constant_signal('Normal', 'n', 1200 * 9.81)
    {'Tire', [V 'Tire (Magic Formula)'], magic, {'L1', 'n', 'L2', 'a', 'R1', 'y8', 'R2', 'h'}}}];
end

function blocks = engine_blocks(T, name)
E = 'sdl_lib/Engines & Motors/';
nearest = {'extrap_method', 'simscape.enum.extrapolation.nearest'};
rpm = 2 * pi / 60;
switch name
    case 'E1'
        % fixture의 엔진은 P/P_max = x + x² − x³ (x = Ω/Ω_0)다. 토크 최대점은 x = 1/2, T = 1.25 P_max/Ω_0다.
        % 연료 소비율 7.5e-8 kg/J = 270 g/kWh.
        peak = {'Trq_max', num2str(1.25 * 150e3 / (4500 * rpm), 17), 'w_Trq_max', '2250', 'P_max', '150', 'w_P_max', '4500', 'w_max', '6000', 'w_min', '500'};
        fuel = {'fc_model', 'sdl.enum.fuel_consumption_model.BSFCSpeedTorque', 'bsfc_tab', '270 * ones(6, 8)'};
        blocks = [{rotary_sensor('b', 'y1', 'y2'); T.constant_signal('Throttle', 'u', 0.5)
            {'Engine', [E 'Generic Engine'], [peak, fuel], {'L1', 'u', 'L2', 'rground', 'R2', 'y3@kg/s', 'R3', 'b'}}
            mechanical('Crank', 'Inertia', [{'inertia', '0.2'}, start('w', 'rad/s', 1000 * rpm)], {'L1', 'b'})
            mechanical('Load', 'RotaryDamper', {'D', '0.5'}, {'L1', 'b', 'R1', 'rground'})}; walls('rotary')];
    case 'E2'
        tables = {'parameterization', 'sdl.enum.AerodynamicPropellerParameterization.Tabulated', 'J_TLU', '[0, 0.4, 0.8, 1.2]', ...
            'kt_TLU_1D', '[0.12, 0.10, 0.06, 0]', 'kp_TLU_1D', '[0.05, 0.048, 0.04, 0.015]'};
        blocks = [{linear_sensor('a', 'y1', 'y2'); T.constant_signal('Speed', 'u', 2 * pi * 40)
            mechanical('Shaft', 'SpeedSource', {}, {'L1', 'r', 'R1', 'u', 'R2', 'rground'})
            {'Propeller', [E 'Aerodynamic~Propeller'], [tables, nearest], {'L1', 'r', 'R1', 'a', 'R2', 'mground'}}
            mechanical('Body', 'Mass', [{'mass', '500'}, start('v', 'm/s', 0)], {'L1', 'a'})
            mechanical('Drag', 'Damper', {'D', '20'}, {'L1', 'a', 'R1', 'mground'})}; walls('linear', 'rotary')];
    case 'E3'
        tables = {'parameterization', 'sdl.enum.PropellerParameterization.Tabulated', 'D', '0.5', 'rho', '1025', 'wake_fraction', '0', ...
            'J_tab_TLU', '[0, 0.3, 0.6, 0.9]', 'kt_tab_fixed', '[0.45, 0.35, 0.22, 0.07]', 'kq_tab_fixed', '[0.06, 0.05, 0.036, 0.016]'};
        blocks = [{rotary_sensor('r', 'y1', 'y2'); linear_sensor('a', 'y3', 'y4'); T.constant_signal('Torque', 'u', 2000)
            mechanical('Drive', 'TorqueSource', {}, {'L1', 'r', 'R1', 'u', 'R2', 'rground'})
            mechanical('Shaft', 'Inertia', [{'inertia', '5'}, start('w', 'rad/s', 20)], {'L1', 'r'})
            {'Propeller', [E 'Marine Propeller'], [tables, nearest], {'L1', 'r', 'R1', 'a', 'R2', 'mground'}}
            mechanical('Hull', 'Mass', [{'mass', '2000'}, start('v', 'm/s', 0)], {'L1', 'a'})
            mechanical('Drag', 'Damper', {'D', '300'}, {'L1', 'a', 'R1', 'mground'})}; walls('linear', 'rotary')];
    case 'E4'
        coefficients = '[0.05, 0.25, 0.42, 0.45, 0.38, 0.25]';
        tables = {'R_rotor', '40', 'pitch_TLU', '[0, 10]', 'lambda_TLU', '[2, 4, 6, 8, 10, 12]', 'Cp_TLU', ['[1; 1] * ' coefficients]};
        blocks = [{rotary_sensor('r', 'y1', 'y2'); T.constant_signal('Wind', 'v', 10); T.constant_signal('Pitch', 'b', 0)
            {'Turbine', [E 'Wind Turbine'], tables, {'L1', 'v', 'L2', 'b', 'R1', 'r'}}
            mechanical('Rotor', 'Inertia', [{'inertia', '1e6'}, start('w', 'rad/s', 1)], {'L1', 'r'})
            mechanical('Generator', 'RotaryDamper', {'D', '2e5'}, {'L1', 'r', 'R1', 'rground'})}; walls('rotary')];
end
end

function blocks = load_blocks(T, name)
I = 'sdl_lib/Inertias & Loads/';
V = 'sdl_lib/Tires & Vehicles/';
switch name
    case 'L1'
        blocks = [{rotary_sensor('a', 'y1', 'y2'); T.sine_signal('Inertia', 'i', 0.5, 1, 1 / pi, 0); T.constant_signal('Torque', 'u', 1)
            {'Load', [I 'Variable Inertia'], start('L', 'kg*m^2/s', 0), {'L1', 'i', 'L2', 'a'}}
            mechanical('Drive', 'TorqueSource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'rground'})}; walls('rotary')];
    case 'L2'
        blocks = [{linear_sensor('a', 'y1', 'y2'); T.sine_signal('Mass', 'i', 1, 2, 1 / (2 * pi), 0); T.constant_signal('Force', 'u', 2)
            {'Load', [I 'Variable Mass'], start('p', 'kg*m/s', 0), {'L1', 'i', 'L2', 'a'}}
            mechanical('Drive', 'ForceSource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'mground'})
            mechanical('Damper', 'Damper', {'D', '0.5'}, {'L1', 'a', 'R1', 'mground'})}; walls('linear')];
    case 'L3'
        values = {'parameterization', 'sdl.enum.loadRotation.elliptical', 'inertia', '0.5', 'mass', '10', 'r_axis', '0.05', 'r_inline', '0.3', 'r_perp', '0.1'};
        blocks = [{rotary_sensor('a', 'y1', 'y2'); T.constant_signal('Torque', 'u', 2); {'Load', [I 'Unbalanced Load'], values, {'L1', 'a'}}
            mechanical('Drive', 'TorqueSource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'rground'})
            mechanical('Damper', 'RotaryDamper', {'D', '0.2'}, {'L1', 'a', 'R1', 'rground'})}; walls('rotary')];
    case {'L4', 'L5'}
        values = {};
        normal = 1000;
        speed = 2;
        if strcmp(name, 'L5')
            values = {'model', 'sdl.enum.rollingResistanceParameterization.velocity'};
            normal = 4000;
            speed = 20;
        end
        blocks = [{linear_sensor('a', 'y1', 'y2'); T.constant_signal('Normal', 'n', normal)
            mechanical('Body', 'Mass', [{'mass', '100'}, start('v', 'm/s', speed)], {'L1', 'a'})
            {'Resistance', [V 'Tire Subcomponents/Rolling Resistance'], values, {'L1', 'n', 'R1', 'a'}}}; walls('linear')];
    case 'L6'
        blocks = [{{'Road', [V 'Road Profile'], start('x', 'm', -5), {'R1', 'a', 'R2', 'y1@rad'}}; T.constant_signal('Speed', 'u', 5)
            mechanical('Drive', 'VelocitySource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'mground'})}; walls('linear')];
    case 'L7'
        blocks = [{rotary_sensor('a', 'y2', 'y3'); T.constant_signal('Brake', 'f', 100); T.constant_signal('Grade', 'g', 5)
            T.constant_signal('Wind', 'w', 2); T.constant_signal('Torque', 'u', 200)
            {'Vehicle', [V 'Longitudinal Vehicle'], start('V_x', 'm/s', 3), {'L1', 'a', 'L2', 'f', 'L3', 'g', 'L4', 'w', 'R1', 'y1@m/s'}}
            mechanical('Drive', 'TorqueSource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'rground'})}; walls('rotary')];
    case 'L8'
        blocks = [{rotary_sensor('a', 'y1', 'y2'); linear_sensor('h', 'y3', 'y4'); T.constant_signal('Normal', 'n', 1000); T.constant_signal('Torque', 'u', 400)
            {'Tire', [V 'Tire (Friction~Parameterized)'], {'model_inertia', 'true', 'wheel_inertia', '1'}, {'L1', 'n', 'L2', 'a', 'R1', 'y5', 'R2', 'h'}}
            mechanical('Drive', 'TorqueSource', {}, {'L1', 'a', 'R1', 'u', 'R2', 'rground'})
            mechanical('Body', 'Mass', [{'mass', '100'}, start('v', 'm/s', 0)], {'L1', 'h'})}; walls('linear', 'rotary')];
    case 'L9'
        blocks = [{T.constant_signal('Wind', 'w', 3); T.constant_signal('Incline', 'b', 0.05); T.constant_signal('Force', 'u', 5000)
            {'Body', [V 'Three-Axle Vehicle~Body'], start('v', 'm/s', 0), {'L1', 'h', 'L2', 'y1@m/s', 'L3', 'w', 'R1', 'y4@N', 'R2', 'y3@N', 'R3', 'y2@N', 'R4', 'b'}}
            mechanical('Drive', 'ForceSource', {}, {'L1', 'h', 'R1', 'u', 'R2', 'mground'})}; walls('linear')];
end
end
