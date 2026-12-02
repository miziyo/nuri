function dog_probe1(output_folder)
% Dog Clutch Two-mode (논리 입력) 검은 상자 시험. 가정한 포트: LConn1 = S (입력), LConn2 = H, RConn1 = X (출력), RConn2 = R.
% 모델: 관성 H (J_H, ω_H0), 관성 R (J_R, ω_R0), R에 토크 τ_R, S = 계단 (s_on에서 1, s_off에서 0).
% 출력: [ω_H, ω_R, X, 센서 토크 (H 쪽, Ideal Torque Sensor가 H와 클러치 사이)].
% 시험:
%   A: J_H 1 (10 rad/s), J_R 1 (0), τ_R 2 N·m, S 0.5 s부터 1, 8 s. 속도가 문턱 안에 들어올 때 결합하는가.
%   B: J_H 1 (1 rad/s), J_R 2 (0.8 rad/s), τ_R 0, S 1 s부터 1, 3 s. 차이 0.2 < 5 rpm에서 결합 순간 속도.
%   C: B와 같고 S가 2 s에 0, τ_R 1 N·m (1.5 s부터): 풂 뒤 토크.
%   D: B와 같고 τ_R = 5000 N·m (1.5 s부터): 최대 토크가 있는가.
%   E: J_H 1 (0.4 rad/s), J_R 1 (0), S 1 s부터 1, 3 s: 차이 0.4 rad/s (< 0.5236).
%   F: J_H 1 (0.6 rad/s), J_R 1 (0), 같은 조건: 차이 0.6 > 0.5236.
tests = {
    'A', 1, 10, 1, 0, 2, 0, 0.5, inf, 8
    'B', 1, 1, 2, 0.8, 0, 0, 1, inf, 3
    'C', 1, 1, 2, 0.8, 1, 1.5, 1, 2, 3
    'D', 1, 1, 2, 0.8, 5000, 1.5, 1, inf, 3
    'E', 1, 0.4, 1, 0, 0, 0, 1, inf, 3
    'F', 1, 0.6, 1, 0, 0, 0, 1, inf, 3
    };
for k = 1:size(tests, 1)
    [name, jh, wh, jr, wr, tau, tau_on, s_on, s_off, t_end] = tests{k, :};
    model = 'dog_probe_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    S = 'fl_lib/Mechanical/Mechanical Sensors/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block([R 'Inertia'], [model '/JH'], 'inertia', num2str(jh), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', num2str(jr), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wr));
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D']);
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    link(model, ports(model, 'JH').LConn(1), ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ports(model, 'JR').LConn(1));
    % S: 두 계단의 차 (s_on에서 1, s_off에서 0).
    add_block('simulink/Sources/Step', [model '/S1'], 'Time', num2str(s_on), 'Before', '0', 'After', '1');
    if isinf(s_off)
        add_block('simulink/Sources/Constant', [model '/S2'], 'Value', '0');
    else
        add_block('simulink/Sources/Step', [model '/S2'], 'Time', num2str(s_off), 'Before', '0', 'After', '1');
    end
    add_block('simulink/Math Operations/Subtract', [model '/Sub']);
    add_line(model, 'S1/1', 'Sub/1');
    add_line(model, 'S2/1', 'Sub/2');
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero');
    add_line(model, 'Sub/1', 'SPS/1');
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'D').LConn(1));
    % R의 토크: tau_on부터 tau.
    add_block('simulink/Sources/Step', [model '/T1'], 'Time', num2str(tau_on), 'Before', '0', 'After', num2str(tau));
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
    add_output(model, ports(model, 'TS').RConn(2), 4);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['dog_' name '.csv']));
        fprintf('%s: 끝 ω_H %.9g ω_R %.9g X %g τ %.6g\n', name, out.yout(end, 1), out.yout(end, 2), out.yout(end, 3), out.yout(end, 4));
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
