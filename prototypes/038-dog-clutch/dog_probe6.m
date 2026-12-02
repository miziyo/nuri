function dog_probe6(output_folder)
% Dog Clutch Two-mode 6차 시험: 결합 충격의 연결 의존성과 시작 규칙. 논리 S = 계단의 합.
% 연결 (topology):
%   'spring': 관성 JH (1, ω_H0) — 스프링 100 N·m/rad — 클러치 H (질량 없는 마디), 관성 JR (1, ω_R0) — 클러치 R.
%   'source': 각속도 원천 (ω_H0 상수) — 클러치 H, 관성 JR (1, ω_R0) — 클러치 R.
%   'gear':   관성 JH (1, ω_H0) — 클러치 H, 클러치 R — Simple Gear (B = 클러치 R, F = JR 쪽, 비 2) — 관성 JR (1, ω_R0).
%   'plain':  관성 JH (1) — H, 관성 JR (1) — R.
% 출력: [JH 각속도, JR 각속도, X, S, 클러치 H 마디 각속도, 클러치 R 마디 각속도].
tests = {
    'T1', 'spring', 0.4, 0, [1 1], {}, 2
    'T2', 'source', 0.4, 0, [1 1], {}, 2
    'T3', 'gear', 0.4, 0, [1 1], {}, 2
    'T4', 'gear', 0.4, 0.3, [1 1], {}, 2
    'U1', 'plain', 1, 0, [0 1], {'initial_state_engaged', 'true'}, 1
    'U2', 'plain', 1, 0.8, [0 0.5], {'initial_state_engaged', 'true'}, 1
    'U3', 'plain', 1, 0.8, [5 1], {'initial_state_engaged', 'true'}, 1
    };
fprintf('synchronizer_dog_clutch_model: %s\n', strjoin(cellstr(string(enumeration('sdl.enum.synchronizer_dog_clutch_model'))), ', '));
fprintf('dog_clutch_model: %s\n', strjoin(cellstr(string(enumeration('sdl.enum.dog_clutch_model'))), ', '));
for k = 1:size(tests, 1)
    [name, topology, wh, wr, steps, params, t_end] = tests{k, :};
    model = 'dog_probe_model6';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    S = 'fl_lib/Mechanical/Mechanical Sensors/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
    hub = ports(model, 'D').LConn(2);
    ring = ports(model, 'D').RConn(2);
    add_block([R 'Inertia'], [model '/JR'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wr));
    jr = ports(model, 'JR').LConn(1);
    switch topology
        case 'source'
            add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/W'], 'constant', num2str(wh));
            add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/Src']);
            link(model, ports(model, 'W').RConn(1), ports(model, 'Src').RConn(1));
            link(model, ports(model, 'Src').LConn(1), hub);
            link(model, ports(model, 'Src').RConn(2), ref);
            jh = hub;
        otherwise
            add_block([R 'Inertia'], [model '/JH'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh));
            jh = ports(model, 'JH').LConn(1);
            if strcmp(topology, 'spring')
                add_block([R 'Rotational Spring'], [model '/K'], 'spr_rate', '100');
                link(model, ports(model, 'K').LConn(1), jh);
                link(model, ports(model, 'K').RConn(1), hub);
            else
                link(model, jh, hub);
            end
    end
    if strcmp(topology, 'gear')
        add_block('sdl_lib/Gears/Simple Gear', [model '/G'], 'ratio', '2');
        link(model, ports(model, 'G').LConn(1), ring);
        link(model, ports(model, 'G').RConn(1), jr);
    else
        link(model, ring, jr);
    end
    count = size(steps, 1);
    add_block('simulink/Math Operations/Add', [model '/Sum'], 'Inputs', repmat('+', 1, count + 1));
    for m = 1:count
        add_block('simulink/Sources/Step', [model '/St' num2str(m)], 'Time', num2str(steps(m, 1)), 'Before', '0', 'After', num2str(steps(m, 2), 17));
        add_line(model, ['St' num2str(m) '/1'], ['Sum/' num2str(m)]);
    end
    add_block('simulink/Sources/Constant', [model '/Zero'], 'Value', '0');
    add_line(model, 'Zero/1', ['Sum/' num2str(count + 1)]);
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero');
    add_line(model, 'Sum/1', 'SPS/1');
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'D').LConn(1));
    rotational_sensor = sprintf('%sIdeal Rotational\nMotion Sensor', S);
    nodes = {jh, jr, [], [], hub, ring};
    for n = [1 2 5 6]
        name_sensor = ['Sen' num2str(n)];
        add_block(rotational_sensor, [model '/' name_sensor]);
        link(model, ports(model, name_sensor).LConn(1), nodes{n});
        link(model, ports(model, name_sensor).RConn(1), ref);
        add_output(model, ports(model, name_sensor).RConn(2), n);
    end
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
        fprintf('%s: 처음 [JH %.6g JR %.6g H %.6g R %.6g X %g]  끝 [JH %.9g JR %.9g H %.9g R %.9g X %g]\n', name, ...
            y(1, 1), y(1, 2), y(1, 5), y(1, 6), y(1, 3), y(end, 1), y(end, 2), y(end, 5), y(end, 6), y(end, 3));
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
