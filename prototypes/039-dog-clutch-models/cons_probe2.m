function cons_probe2(output_folder)
% Dog Clutch "Dynamic with backlash" (conserving 변속 연결) 검은 상자 시험 1.
% 포트 (가정): LConn1 = S (직선 보존), LConn2 = H, RConn1 = X (출력), RConn2 = R.
% 모델: 각속도 원천 (ω) → 토크 센서 → H, R → 기준. S 마디: 힘 원천 F (S − 기준), 직선 운동 센서, 질량 m (선택).
% 출력: [토크, X, S 위치, S 속도, F].
% 공통: model backlash, shift_linkage conserving, stiffness 100, damping 1, backlash 10°, 이빨 6.
% 시험 2: 이빨 맞음 각 범위 (힘 5 N, ω 0), 그리고 직선 스프링 (S − 기준)으로 z를 붙잡아 토크가 생기는 위치.
% 열: 이름, 힘, ω, 질량, 매개변수, 끝 시각, 직선 스프링 강성 (0이면 없음).
tests = {
    'D1', 5, 0, 0, {'init_rel_angle', '4'}, 0.2, 0
    'D2', 5, 0, 0, {'init_rel_angle', '6'}, 0.2, 0
    'D3', 5, 0, 0, {'init_rel_angle', '10'}, 0.2, 0
    'D4', 5, 0, 0, {'init_rel_angle', '-4.9'}, 0.2, 0
    'D5', 5, 0, 0, {'init_rel_angle', '-5.1'}, 0.2, 0
    'D6', 5, 0.5, 0, {}, 0.5, 1000
    'D7', 8, 0.5, 0, {}, 0.5, 1000
    'D8', 6.5, 0.5, 0, {}, 0.5, 1000
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'shift_linkage', 'sdl.enum.shift_linkage.conserving', ...
    'clutch_stiffness', '100', 'clutch_damping', '1'};
for k = 1:size(tests, 1)
    [name, force, w, mass, params, t_end, spring] = tests{k, :};
    model = 'cons_probe_model2';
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
    all_params = [base, params];
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], all_params{:});
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/W'], 'constant', num2str(w, 17));
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/Src']);
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    link(model, ports(model, 'W').RConn(1), ports(model, 'Src').RConn(1));
    link(model, ports(model, 'Src').RConn(2), ref);
    link(model, ports(model, 'Src').LConn(1), ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ref);
    s_node = ports(model, 'D').LConn(1);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/F'], 'constant', num2str(force, 17));
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
    link(model, ports(model, 'F').RConn(1), ports(model, 'FS').RConn(1));
    link(model, ports(model, 'FS').LConn(1), s_node);
    link(model, ports(model, 'FS').RConn(2), tref);
    if mass > 0
        add_block([T 'Mass'], [model '/M'], 'mass', num2str(mass, 17));
        link(model, ports(model, 'M').LConn(1), s_node);
    end
    if spring > 0
        add_block([T 'Translational Spring'], [model '/KS'], 'spr_rate', num2str(spring, 17));
        link(model, ports(model, 'KS').LConn(1), s_node);
        link(model, ports(model, 'KS').RConn(1), tref);
    end
    sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor');
    add_block(sensor, [model '/MS']);
    link(model, ports(model, 'MS').LConn(1), s_node);
    link(model, ports(model, 'MS').RConn(1), tref);
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'D').RConn(1), 2);
    add_output(model, ports(model, 'MS').RConn(3), 3);
    add_output(model, ports(model, 'MS').RConn(2), 4);
    add_output(model, ports(model, 'F').RConn(1), 5);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['cons_' name '.csv']));
        y = out.yout;
        fprintf('%s: 끝 T %.6g X %.9g z %.9g v %.6g | X 범위 [%.6g, %.6g]\n', name, y(end, 1), y(end, 2), y(end, 3), y(end, 4), min(y(:, 2)), max(y(:, 2)));
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
            for d = 1:numel(ex.cause{c}.cause)
                message = [message ' | ' ex.cause{c}.cause{d}.message];
            end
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
