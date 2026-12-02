function bl_probe6(output_folder)
% Dog Clutch "Dynamic with backlash" (PS) 검은 상자 시험 6: 관성 JH — 토크 센서 — 클러치 — 관성 JR. 토크가 ω에 되먹임된다.
% 출력: [센서 토크, X, ω_H, ω_R, z]. 공통: stiffness 100, damping 0.1, backlash 10°, 이빨 6, J 0.01 kg·m².
%   G1: z 0.012 (처음부터 결합), ω_H0 80, ω_R0 0: 이음매를 넘고 (이빨 건너뜀) 데드존에서 덜컹거림.
%   G2: z 램프 1 m/s (t = 6 ms에 결합), ω_H0 80: 돌던 중 결합.
%   G3: z 0.012, ω_H0 3: 데드존 안 왕복 (양쪽 면 접촉).
tests = {
    'G1', 'const', 0.012, 80, {}, 1
    'G2', 'ramp', 1, 80, {}, 1
    'G3', 'const', 0.012, 3, {}, 1
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'clutch_stiffness', '100', 'clutch_damping', '0.1'};
for k = 1:size(tests, 1)
    [name, z_kind, z_value, wh, params, t_end] = tests{k, :};
    all_params = [base, params];
    model = 'bl_probe_model6';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], all_params{:});
    add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh, 17));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    jh = ports(model, 'JH').LConn(1);
    jr = ports(model, 'JR').LConn(1);
    link(model, jh, ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), jr);
    if strcmp(z_kind, 'const')
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Z'], 'constant', num2str(z_value, 17));
    else
        add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/Z'], 'slope', num2str(z_value, 17), 'start_time', '0', 'initial_output', '0');
    end
    link(model, ports(model, 'Z').RConn(1), ports(model, 'D').LConn(1));
    rotational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
    add_block(rotational_sensor, [model '/SH']);
    link(model, ports(model, 'SH').LConn(1), jh);
    link(model, ports(model, 'SH').RConn(1), ref);
    add_block(rotational_sensor, [model '/SR']);
    link(model, ports(model, 'SR').LConn(1), jr);
    link(model, ports(model, 'SR').RConn(1), ref);
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'D').RConn(1), 2);
    add_output(model, ports(model, 'SH').RConn(2), 3);
    add_output(model, ports(model, 'SR').RConn(2), 4);
    add_output(model, ports(model, 'Z').RConn(1), 5);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['bl_' name '.csv']));
        y = out.yout;
        fprintf('%s: 토크 범위 [%.6g, %.6g], 끝 ω_H %.9g ω_R %.9g\n', name, min(y(:, 1)), max(y(:, 1)), y(end, 3), y(end, 4));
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
