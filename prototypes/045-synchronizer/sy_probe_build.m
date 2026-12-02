function sy_probe_build(name)
% Synchronizer 시험 모델 sy_probe_model을 만든다 (기본 매개변수). 포트: LConn(1) = S, LConn(2) = R, RConn(1) = X1, RConn(2) = X2, RConn(3) = H.
% 모델: 관성 JH 0.05 (20 rad/s) — H, R — 관성 JR 0.1 (0), 감쇠 dH 0.05 (H − 기준), dR 0.3 (R − 기준). S: 질량 1 kg (처음 속도 0), 힘 원천 F.
% 시험:
%   SY1 (model clutch): F = 램프 800 N/s (0 s부터) + 램프 −800 N/s (0.9 s부터) + 계단 −1500 N (2.0 s). 3 s.
%   SY2: SY1과 같고 model backlash.  SY3: SY1과 같고 model dynamicmodal.
%   SY4 (넘침, clutch): F = 계단 0 s +300, 0.5 s +400, 2.0 s −1500 N. 3 s.
params = {};
switch name
    case 'SY2'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.backlash'};
    case 'SY3'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal'};
end
model = 'sy_probe_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
R = 'fl_lib/Mechanical/Rotational Elements/';
T = 'fl_lib/Mechanical/Translational Elements/';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
add_block([T 'Mechanical Translational Reference'], [model '/TRef']);
ref = ports(model, 'Ref').LConn(1);
tref = ports(model, 'TRef').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
add_block('sdl_lib/Clutches/Synchronizer', [model '/Y'], params{:});
add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '20');
add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
h = ports(model, 'JH').LConn(1);
r = ports(model, 'JR').LConn(1);
link(model, h, ports(model, 'Y').RConn(3));
link(model, r, ports(model, 'Y').LConn(2));
add_damper(model, 'dH', '0.05', h, ref);
add_damper(model, 'dR', '0.3', r, ref);
s = ports(model, 'Y').LConn(1);
add_block([T 'Mass'], [model '/M'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
link(model, ports(model, 'M').LConn(1), s);
add_block('simulink/Math Operations/Add', [model '/FSum'], 'Inputs', '+++');
if strcmp(name, 'SY4')
    items = [0 300; 0.5 400; 2.0 -1500];
    for m = 1:3
        add_block('simulink/Sources/Step', [model '/F' num2str(m)], 'Time', num2str(items(m, 1), 17), 'Before', '0', 'After', num2str(items(m, 2), 17));
        add_line(model, ['F' num2str(m) '/1'], ['FSum/' num2str(m)]);
    end
else
    add_block('simulink/Sources/Ramp', [model '/F1'], 'slope', '800', 'start', '0', 'InitialOutput', '0');
    add_block('simulink/Sources/Ramp', [model '/F2'], 'slope', '-800', 'start', '0.9', 'InitialOutput', '0');
    add_block('simulink/Sources/Step', [model '/F3'], 'Time', '2', 'Before', '0', 'After', '-1500');
    for m = 1:3
        add_line(model, ['F' num2str(m) '/1'], ['FSum/' num2str(m)]);
    end
end
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', 'N');
add_line(model, 'FSum/1', 'SPS/1');
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
link(model, ports(model, 'SPS').RConn(1), ports(model, 'FS').RConn(1));
link(model, ports(model, 'FS').LConn(1), s);
link(model, ports(model, 'FS').RConn(2), tref);
rotational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
add_block(rotational_sensor, [model '/SH']);
link(model, ports(model, 'SH').LConn(1), h);
link(model, ports(model, 'SH').RConn(1), ref);
add_block(rotational_sensor, [model '/SR']);
link(model, ports(model, 'SR').LConn(1), r);
link(model, ports(model, 'SR').RConn(1), ref);
translational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor');
add_block(translational_sensor, [model '/MS']);
link(model, ports(model, 'MS').LConn(1), s);
link(model, ports(model, 'MS').RConn(1), tref);
add_output(model, ports(model, 'SH').RConn(2), 1);
add_output(model, ports(model, 'SR').RConn(2), 2);
add_output(model, ports(model, 'Y').RConn(1), 3);
add_output(model, ports(model, 'Y').RConn(2), 4);
add_output(model, ports(model, 'MS').RConn(3), 5);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
    'StopTime', '3', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 3, 3001)');
end

function add_damper(model, name, value, a, b)
add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', [model '/' name], 'D', value);
link(model, ports(model, name).LConn(1), a);
link(model, ports(model, name).RConn(1), b);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
