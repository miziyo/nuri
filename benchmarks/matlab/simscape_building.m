function model = simscape_building(N)
% 방 N개가 한 줄로 붙은 건물을 Simscape Thermal 블록과 Simulink 신호 블록으로 만든다 (작업 013).
% 방 i: 열용량 C = 1e5 J/K, 이웃 방 사이 R_wall = 0.01 K/W, 바깥(273.15 K) 사이 R_out = 0.02 K/W.
% 방마다 비례 제어기: Q_i = k (T_set,i - T_i), k = 200 W/K.
% 초기 온도 T_i(0) = 283.15 + 10 (i-1)/(N-1) K, 목표 온도 T_set,i = 288.15 + 7 mod(37 i, N)/N K.
% Nuri의 benchmarks와 같은 식과 값이다.
model = sprintf('building_%d', N);
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
capacity = 1e5;
r_wall = 0.01;
r_out = 0.02;
gain = 200;
q_lib = sprintf('fl_lib/Thermal/Thermal Sources/Controlled Heat Flow\nRate Source');
s_lib = 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor';

add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', [model '/Outside'], 'temperature', '273.15');
add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', [model '/Reference']);
outside = get_param([model '/Outside'], 'PortHandles');
reference = get_param([model '/Reference'], 'PortHandles');
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), outside.LConn(1));

room_port = zeros(1, N);
for i = 1:N
    y = 120 * i;
    initial_K = 283.15 + 10 * (i - 1) / max(N - 1, 1);
    setpoint_K = 288.15 + 7 * mod(37 * i, N) / N;
    mass = sprintf('%s/Room_%d', model, i);
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', mass, 'mass', sprintf('%.17g', capacity), ...
        'sp_heat', '1', 'T_specify', 'on', 'T_priority', 'High', 'T', sprintf('%.17g', initial_K), ...
        'Position', [400, y, 440, y + 40]);
    ports = get_param(mass, 'PortHandles');
    room_port(i) = ports.LConn(1);
    % 바깥 벽
    wall = sprintf('%s/Out_%d', model, i);
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Resistance', wall, 'resistance', sprintf('%.17g', r_out));
    wall_ports = get_param(wall, 'PortHandles');
    add_line(model, wall_ports.LConn(1), room_port(i));
    add_line(model, wall_ports.RConn(1), outside.LConn(1));
    % 제어 루프: 센서 -> PS-Simulink -> (목표 - 온도) -> 게인 -> Simulink-PS -> 열원
    sensor = sprintf('%s/Sensor_%d', model, i);
    add_block(s_lib, sensor, 'temperature_measure', 'foundation.enum.MeasurementReference.absolute');
    to_signal = sprintf('%s/ToSignal_%d', model, i);
    add_block(sprintf('nesl_utility/PS-Simulink\nConverter'), to_signal);
    setpoint = sprintf('%s/Set_%d', model, i);
    add_block('simulink/Sources/Constant', setpoint, 'Value', sprintf('%.17g', setpoint_K));
    error_block = sprintf('%s/Error_%d', model, i);
    add_block('simulink/Math Operations/Sum', error_block, 'Inputs', '+-');
    controller = sprintf('%s/Gain_%d', model, i);
    add_block('simulink/Math Operations/Gain', controller, 'Gain', sprintf('%.17g', gain));
    to_physical = sprintf('%s/ToPhysical_%d', model, i);
    % 입력 필터를 쓰지 않는다: 제어 신호가 그대로 열원에 들어가야 Nuri 모델과 같은 식이 된다.
    add_block(sprintf('nesl_utility/Simulink-PS\nConverter'), to_physical, 'FilteringAndDerivatives', 'zero');
    heater = sprintf('%s/Heater_%d', model, i);
    add_block(q_lib, heater);
    sensor_ports = get_param(sensor, 'PortHandles');
    to_signal_ports = get_param(to_signal, 'PortHandles');
    setpoint_ports = get_param(setpoint, 'PortHandles');
    error_ports = get_param(error_block, 'PortHandles');
    controller_ports = get_param(controller, 'PortHandles');
    to_physical_ports = get_param(to_physical, 'PortHandles');
    heater_ports = get_param(heater, 'PortHandles');
    add_line(model, sensor_ports.LConn(1), room_port(i));
    add_line(model, sensor_ports.RConn(1), to_signal_ports.LConn(1));
    add_line(model, setpoint_ports.Outport(1), error_ports.Inport(1));
    add_line(model, to_signal_ports.Outport(1), error_ports.Inport(2));
    add_line(model, error_ports.Outport(1), controller_ports.Inport(1));
    add_line(model, controller_ports.Outport(1), to_physical_ports.Inport(1));
    % 열원: 물리 신호 입력은 RConn(1), 열은 LConn(1) 쪽 절점으로 들어간다 (검수 실험으로 확인).
    add_line(model, to_physical_ports.RConn(1), heater_ports.RConn(1));
    add_line(model, heater_ports.LConn(1), room_port(i));
    add_line(model, heater_ports.RConn(2), reference.LConn(1));
end
for i = 1:N-1
    wall = sprintf('%s/Wall_%d', model, i);
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Resistance', wall, 'resistance', sprintf('%.17g', r_wall));
    wall_ports = get_param(wall, 'PortHandles');
    add_line(model, wall_ports.LConn(1), room_port(i));
    add_line(model, wall_ports.RConn(1), room_port(i + 1));
end
end
