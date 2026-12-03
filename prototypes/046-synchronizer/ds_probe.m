function ds_probe(output_folder, names)
% Double-Sided Synchronizer 검은 상자 시험 (기본 매개변수). 포트: LConn = (S, R, HA), RConn = (X1, X2, HB).
% 모델: 관성 JA 0.05 (HA, 20 rad/s), JB 0.05 (HB, −10 rad/s), JR 0.1 (R, 0), 감쇠 0.05 (HA), 0.05 (HB), 0.3 (R), 모두 기준으로.
% S: 질량 1 kg (처음 속도 0), 힘 원천 F = 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (1.5 s) + 계단 +780 N (2.5 s).
%   양의 F는 B 쪽 (direction +1)을 물리고, 1.5 s의 −780 N은 B를 떼고 A 쪽 (direction −1)을 물린다. 3 s.
% 출력: [ω_HA, ω_R, ω_HB, X1, X2, x_S].
% 시험: DS1 model clutch, DS2 backlash, DS3 dynamicmodal.
if nargin < 2
    names = {'DS1', 'DS2', 'DS3'};
end
for k = 1:numel(names)
    name = names{k};
    params = {};
    switch name
        case 'DS2'
            params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.backlash'};
        case 'DS3'
            params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal'};
    end
    model = 'ds_probe_model';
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
    add_block('sdl_lib/Clutches/Double-Sided Synchronizer', [model '/Y'], params{:});
    add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '20');
    add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '-10');
    add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
    ha = ports(model, 'JA').LConn(1);
    hb = ports(model, 'JB').LConn(1);
    r = ports(model, 'JR').LConn(1);
    link(model, ha, ports(model, 'Y').LConn(3));
    link(model, r, ports(model, 'Y').LConn(2));
    link(model, hb, ports(model, 'Y').RConn(3));
    add_damper(model, 'dA', '0.05', ha, ref);
    add_damper(model, 'dB', '0.05', hb, ref);
    add_damper(model, 'dR', '0.3', r, ref);
    s = ports(model, 'Y').LConn(1);
    add_block([T 'Mass'], [model '/M'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
    link(model, ports(model, 'M').LConn(1), s);
    add_block('simulink/Math Operations/Add', [model '/FSum'], 'Inputs', '++++');
    add_block('simulink/Sources/Ramp', [model '/F1'], 'slope', '800', 'start', '0', 'InitialOutput', '0');
    add_block('simulink/Sources/Ramp', [model '/F2'], 'slope', '-800', 'start', '0.9', 'InitialOutput', '0');
    add_block('simulink/Sources/Step', [model '/F3'], 'Time', '1.5', 'Before', '0', 'After', '-1500');
    add_block('simulink/Sources/Step', [model '/F4'], 'Time', '2.5', 'Before', '0', 'After', '780');
    for m = 1:4
        add_line(model, ['F' num2str(m) '/1'], ['FSum/' num2str(m)]);
    end
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', 'N');
    add_line(model, 'FSum/1', 'SPS/1');
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'FS').RConn(1));
    link(model, ports(model, 'FS').LConn(1), s);
    link(model, ports(model, 'FS').RConn(2), tref);
    rotational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
    sensed = {ha, r, hb};
    for m = 1:3
        sensor = ['SW' num2str(m)];
        add_block(rotational_sensor, [model '/' sensor]);
        link(model, ports(model, sensor).LConn(1), sensed{m});
        link(model, ports(model, sensor).RConn(1), ref);
        add_output(model, ports(model, sensor).RConn(2), m);
    end
    translational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor');
    add_block(translational_sensor, [model '/MS']);
    link(model, ports(model, 'MS').LConn(1), s);
    link(model, ports(model, 'MS').RConn(1), tref);
    add_output(model, ports(model, 'Y').RConn(1), 4);
    add_output(model, ports(model, 'Y').RConn(2), 5);
    add_output(model, ports(model, 'MS').RConn(3), 6);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', '3', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 3, 3001)');
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['ds_' name '.csv']));
        y = out.yout;
        fprintf('%s: 끝 ω_HA %.9g ω_R %.9g ω_HB %.9g X1 %.6g X2 %.6g x_S %.6g | x_S 범위 [%.6g, %.6g]\n', name, y(end, 1), ...
            y(end, 2), y(end, 3), y(end, 4), y(end, 5), y(end, 6), min(y(:, 6)), max(y(:, 6)));
        for t = [0.5 1.0 1.4 2.0 2.4 2.9]
            index = round(t * 1000) + 1;
            fprintf('   t %.1f: ω_HA %.6g ω_R %.6g ω_HB %.6g X1 %.6g X2 %.6g x_S %.6g\n', t, y(index, :));
        end
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
        end
        fprintf('%s 실패: %s\n', name, regexprep(message, '\s+', ' '));
    end
    close_system(model, 0);
end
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
