function dog_probe4(output_folder)
% Dog Clutch Two-mode 4차 시험. S = 계단의 합 ('steps' [t1 Δ1; t2 Δ2; ...]). τ_R = [시각, 값].
% Q1: 논리, ω_H0 0.4, S 1 (1 s) → 2 (2 s), τ_R 0.1 (1.5 s): S = 2에서 풀리는가.
% Q2: PS, ω_H0 1, z 0.01 (0.5 s부터), τ_R 0.5 (0 s): 위치가 먼저, 속도가 나중에 맞을 때.
% Q3: 논리, 처음 잠김, ω_H0 1, ω_R0 0.8, S 1 (0 s부터): 처음 속도가 다를 때.
% Q4: 논리, 처음 잠김, ω_H0 0.4, S 0: 시작에서 풀리는가.
% Q5: 논리, ω_H0 0.4, S 1 (0 s부터).
% Q6: 논리, ω_H0 0.4, S 1 (1 s) → 0 (2 s) → 1 (2.5 s), τ_R 0.1 (1.5 s): 다시 결합.
tests = {
    'Q1', 0.4, 0, 'steps', [1 1; 2 1], {}, 3, [1.5, 0.1]
    'Q2', 1, 0, 'steps', [0.5 0.01], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 2, [0, 0.5]
    'Q3', 1, 0.8, 'steps', [0 1], {'initial_state_engaged', 'true'}, 1, [100, 0]
    'Q4', 0.4, 0, 'steps', [5 0], {'initial_state_engaged', 'true'}, 1, [100, 0]
    'Q5', 0.4, 0, 'steps', [0 1], {}, 1, [100, 0]
    'Q6', 0.4, 0, 'steps', [1 1; 2 -1; 2.5 1], {}, 3, [1.5, 0.1]
    };
for k = 1:size(tests, 1)
    [name, wh, wr, kind, values, params, t_end, torque] = tests{k, :};
    model = 'dog_probe_model4';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    S = 'fl_lib/Mechanical/Mechanical Sensors/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block([R 'Inertia'], [model '/JH'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wr));
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
    link(model, ports(model, 'JH').LConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ports(model, 'JR').LConn(1));
    count = size(values, 1);
    add_block('simulink/Math Operations/Add', [model '/Sum'], 'Inputs', repmat('+', 1, count + 1));
    for m = 1:count
        add_block('simulink/Sources/Step', [model '/St' num2str(m)], 'Time', num2str(values(m, 1)), 'Before', '0', 'After', num2str(values(m, 2)));
        add_line(model, ['St' num2str(m) '/1'], ['Sum/' num2str(m)]);
    end
    add_block('simulink/Sources/Constant', [model '/Zero'], 'Value', '0');
    add_line(model, 'Zero/1', ['Sum/' num2str(count + 1)]);
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero');
    add_line(model, 'Sum/1', 'SPS/1');
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'D').LConn(1));
    add_block('simulink/Sources/Step', [model '/T1'], 'Time', num2str(torque(1)), 'Before', '0', 'After', num2str(torque(2)));
    add_block('nesl_utility/Simulink-PS Converter', [model '/TPS'], 'FilteringAndDerivatives', 'zero');
    add_line(model, 'T1/1', 'TPS/1');
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src']);
    link(model, ports(model, 'TPS').RConn(1), ports(model, 'Src').RConn(1));
    link(model, ports(model, 'Src').LConn(1), ports(model, 'JR').LConn(1));
    link(model, ports(model, 'Src').RConn(2), ref);
    rotational_sensor = sprintf('%sIdeal Rotational\nMotion Sensor', S);
    add_block(rotational_sensor, [model '/SH']);
    link(model, ports(model, 'SH').LConn(1), ports(model, 'JH').LConn(1));
    link(model, ports(model, 'SH').RConn(1), ref);
    add_output(model, ports(model, 'SH').RConn(2), 1);
    add_block(rotational_sensor, [model '/SR']);
    link(model, ports(model, 'SR').LConn(1), ports(model, 'JR').LConn(1));
    link(model, ports(model, 'SR').RConn(1), ref);
    add_output(model, ports(model, 'SR').RConn(2), 2);
    add_output(model, ports(model, 'D').RConn(1), 3);
    add_block('simulink/Sinks/Out1', [model '/out4'], 'Port', '4');
    add_line(model, 'Sum/1', 'out4/1');
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['dog_' name '.csv']));
        y = out.yout;
        changes = find(diff(y(:, 3)) ~= 0);
        text = '';
        for c = changes(:)'
            text = [text sprintf(' [t %.4f S %.6g X %g→%g]', out.tout(c + 1), y(c + 1, 4), y(c, 3), y(c + 1, 3))];
        end
        fprintf('%s: 끝 ω_H %.9g ω_R %.9g X %g;%s\n', name, y(end, 1), y(end, 2), y(end, 3), text);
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
