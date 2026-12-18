function simscape_multibody_interface(output_folder)
% 작업 060b: MI1, MI2 (수레-진자와 1D 회로망, Multibody Interface 2개)의 Simscape 기록을 만든다.
% Nuri 쪽 같은 모델: benchmarks/multibody_interface_fixtures.jl. 열은 multibody_interface_reference.m과 같다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. MI2에서는 Solver Configuration의 기본 거름 (1e-3 s)이 걸린다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for name = {'MI1', 'MI2'}
    model = build_model(name{1});
    set_param(model, 'StopTime', '4', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 4, 201)', ...
        'SaveOutput', 'on', 'SaveFormat', 'Array', 'ReturnWorkspaceOutputs', 'on');
    out = sim(model);
    table = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_multibody_interface_' name{1} '.csv']), 'w');
    fprintf(file_id, 't_s,x_m,q_rad,v_m_s,w_rad_s,f_N,t_N_m,mass_v_m_s,inertia_w_rad_s\n');
    fprintf(file_id, [repmat('%.17e,', 1, 8) '%.17e\n'], table');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
model = ['nuri_multibody_interface_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('sm_lib');
load_system('nesl_utility');
load_system('fl_lib');
% 기구: World - 직선 관절 (World x축) - 수레 - 회전 관절 (z축) - 막대
add_block('sm_lib/Frames and Transforms/World Frame', [model '/World']);
add_block('sm_lib/Utilities/Mechanism Configuration', [model '/Gravity'], 'GravityVector', '[0 -9.80665 0]');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
world = ports(model, 'World').RConn(1);
link(model, ports(model, 'Gravity').RConn(1), world);
link(model, ports(model, 'Solver').RConn(1), world);
rail = add_transform(model, 'rail', world, [0 0 0], 90);
slide = add_joint(model, 'slide', 'Prismatic Joint', rail, 0.1, 0.4, 'm', 'm/s');
cart = add_transform(model, 'cart_frame', slide.F, [0 0 0], -90);
add_brick(model, 'cart', cart, [0.4 0.2 0.2], 4);
pin = add_joint(model, 'pin', 'Revolute Joint', cart, -0.8, 1.5, 'rad', 'rad/s');
center = add_transform(model, 'center', pin.F, [0.5 0 0], 0);
add_brick(model, 'rod', center, [1 0.1 0.05], 2);
% 1D 회로망
interfaces = 'fl_lib/Mechanical/Multibody Interfaces/';
translational = 'fl_lib/Mechanical/Translational Elements/';
rotational = 'fl_lib/Mechanical/Rotational Elements/';
[mass_v, force] = add_network(model, 'T', [interfaces 'Translational Multibody Interface'], slide, name, ...
    {[translational 'Translational Spring'], 'spr_rate', '300'}, {[translational 'Translational Damper'], 'D', '5'}, ...
    {[translational 'Mass'], 'mass', '1.5', 'v', '0.4'}, [translational 'Mechanical Translational Reference'], ...
    'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', ...
    'fl_lib/Mechanical/Mechanical Sensors/Ideal Translational Motion Sensor', {'20', '5', '0'});
[inertia_w, torque] = add_network(model, 'R', [interfaces 'Rotational Multibody Interface'], pin, name, ...
    {[rotational 'Rotational Spring'], 'spr_rate', '40'}, {[rotational 'Rotational Damper'], 'D', '0.5'}, ...
    {[rotational 'Inertia'], 'inertia', '0.3', 'w', '1.5'}, [rotational 'Mechanical Rotational Reference'], ...
    'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', ...
    'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor', {'6', '3', '0.5'});
signals = [slide.position, pin.position, slide.velocity, pin.velocity, force, torque, mass_v, inertia_w];
for index = 1:numel(signals)
    add_output(model, signals(index), index);
end
end

function [velocity, actuation] = add_network(model, tag, interface_path, joint, name, spring, damper, storage, ...
    reference_path, source_path, sensor_path, sine)
% 인터페이스 포트: RConn = (속도 입력, R), LConn = (힘 출력, C)
add_block(interface_path, [model '/' tag '_interface']);
h = ports(model, [tag '_interface']);
link(model, joint.velocity, h.RConn(1));
link(model, h.LConn(1), joint.actuation);
actuation = h.LConn(1);
joint_node = h.RConn(2);
add_block(reference_path, [model '/' tag '_ground']);
g = ports(model, [tag '_ground']);
ground = [g.LConn g.RConn];
link(model, h.LConn(2), ground(1));
start = storage{5};
if strcmp(name, 'MI1')
    start = '0';
end
% 저장 요소의 처음 속도는 우선순위 높음으로 정한다.
add_block(storage{1}, [model '/' tag '_storage'], storage{2}, storage{3}, storage{4}, start, ...
    [storage{4} '_specify'], 'on', [storage{4} '_priority'], 'High');
s = ports(model, [tag '_storage']);
storage_port = [s.LConn s.RConn];
add_block(damper{1}, [model '/' tag '_damper'], damper{2}, damper{3});
d = ports(model, [tag '_damper']);
if strcmp(name, 'MI1')
    mass_node = storage_port(1);
    add_block(spring{1}, [model '/' tag '_spring'], spring{2}, spring{3});
    k = ports(model, [tag '_spring']);
    link(model, mass_node, k.LConn(1));
    link(model, joint_node, k.RConn(1));
    link(model, joint_node, d.RConn(1));
    link(model, mass_node, d.LConn(1));
else
    mass_node = joint_node;
    link(model, mass_node, storage_port(1));
    link(model, mass_node, d.LConn(1));
    link(model, ground(1), d.RConn(1));
end
% 원천: 양의 신호가 질량 쪽 절점을 민다. 포트는 PC에서 확인했다: LConn = R, RConn = (S, C).
add_block(source_path, [model '/' tag '_source']);
q = ports(model, [tag '_source']);
link(model, mass_node, q.LConn(1));
link(model, ground(1), q.RConn(2));
add_block('simulink/Sources/Sine Wave', [model '/' tag '_sine'], 'Amplitude', sine{1}, 'Frequency', sine{2}, ...
    'Phase', sine{3}, 'SampleTime', '0');
add_block('nesl_utility/Simulink-PS Converter', [model '/' tag '_to_ps']);
converter = ports(model, [tag '_to_ps']);
link(model, ports(model, [tag '_sine']).Outport(1), converter.Inport(1));
link(model, converter.RConn(1), q.RConn(1));
% 운동 센서: LConn = R, RConn = (C, 속도, 위치)
add_block(sensor_path, [model '/' tag '_sensor']);
m = ports(model, [tag '_sensor']);
link(model, mass_node, m.LConn(1));
link(model, ground(1), m.RConn(1));
velocity = m.RConn(2);
end

% 직선 관절도 힘 입력의 매개변수 이름이 TorqueActuationMode다 (R2026a에서 확인).
function joint = add_joint(model, name, block, base, position, velocity, position_unit, velocity_unit)
add_block(['sm_lib/Joints/' block], [model '/' name], 'SensePosition', 'on', 'SenseVelocity', 'on', ...
    'TorqueActuationMode', 'InputTorque', ...
    'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', 'PositionTargetValue', num2str(position, 17), ...
    'PositionTargetValueUnits', position_unit, 'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', ...
    'VelocityTargetValue', num2str(velocity, 17), 'VelocityTargetValueUnits', velocity_unit);
h = ports(model, name);
link(model, base, h.LConn(1));
joint = struct('F', h.RConn(1), 'actuation', h.LConn(2), 'position', h.RConn(2), 'velocity', h.RConn(3));
end

function frame = add_transform(model, name, base, translation, angle_deg)
parameters = {'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(translation)};
if angle_deg ~= 0
    parameters = [parameters, {'RotationMethod', 'ArbitraryAxis', 'RotationArbitraryAxis', '[0 1 0]', ...
        'RotationAngle', num2str(angle_deg)}];
end
add_block('sm_lib/Frames and Transforms/Rigid Transform', [model '/' name], parameters{:});
h = ports(model, name);
link(model, base, h.LConn(1));
frame = h.RConn(1);
end

function add_brick(model, name, frame, dimensions, mass)
add_block('sm_lib/Body Elements/Brick Solid', [model '/' name], 'BrickDimensions', mat2str(dimensions), ...
    'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Mass', 'Mass', num2str(mass));
h = ports(model, name);
link(model, frame, [h.LConn h.RConn]);
end

function add_output(model, port, index)
converter = ['out' num2str(index) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
link(model, port, ports(model, converter).LConn(1));
add_block('simulink/Sinks/Out1', [model '/out' num2str(index)], 'Port', num2str(index));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(index)]).Inport(1));
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end
