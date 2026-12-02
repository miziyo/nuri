function fc_probe2(output_folder)
% Dog Clutch "Friction clutch approximation" (PS) 검은 상자 시험 2: 관성 둘, 잠김과 풀림.
% 모델: 관성 JH (ω_H0) — 토크 센서 — 클러치 H, 클러치 R — 관성 JR (ω_R0). 토크 원천 τ_H (JH). S = z [m].
% 출력: [센서 토크, X, ω_H, ω_R].
% 신호 표기: {'const', 값}, {'ramp', 기울기} (0 s, 처음 0), {'ramp2', 처음 값, 기울기, 시작 시각}.
% 시험 (클러치 기본값, 미끄러짐 토크 = 1000 clamp((z − 0.006)/0.007, 0, 1) sign(Δω), 시험 F1~F10):
%   G1: JH 1 (10), JR 2 (0), z 0.013: 미끄러짐 뒤 잠김 (t = 10/1500).
%   G2: G1과 같고 z 0.0075 (214.29 N·m): 부분 결합에서 잠김.
%   G3: JH 1 (0), JR 2 (0), z 0.0075, τ_H 램프 1000 N·m/s: 잠긴 채 시작? 정지 마찰 한계 (풀림 τ = 321.4이면 같음).
%   G4: JH 1 (0.1), JR 2 (0), z 0.00601: 느린 접근, 잠김 순간의 Δω (속도 허용치).
%   G5: JH 1 (10), JR 2 (0), z 램프 0.01 m/s, 1.5 s: 결합하며 잠김.
%   G6: JH 1 (0), JR 2 (0), τ_H 100, z = 0.0075에서 0.1 s부터 −0.001 m/s: λ가 줄어 풀림 (z 6.4667 mm 예상).
%   G7: JH 1 (10), JR 2 (0), z 0.013, initial_state_engaged true: 처음 잠김 + 속도 차.
%   G8: JH 1 (0), JR 2 (0), τ_H 100, z 0.004, initial_state_engaged true: 결합 위치 밖에서 처음 잠김.
tests = {
    'G1', 1, 10, 2, 0, {'const', 0}, {'const', 0.013}, {}, 0.1
    'G2', 1, 10, 2, 0, {'const', 0}, {'const', 0.0075}, {}, 0.1
    'G3', 1, 0, 2, 0, {'ramp', 1000}, {'const', 0.0075}, {}, 0.5
    'G4', 1, 0.1, 2, 0, {'const', 0}, {'const', 0.00601}, {}, 0.1
    'G5', 1, 10, 2, 0, {'const', 0}, {'ramp', 0.01}, {}, 1.5
    'G6', 1, 0, 2, 0, {'const', 100}, {'ramp2', 0.0075, -0.001, 0.1}, {}, 1.5
    'G7', 1, 10, 2, 0, {'const', 0}, {'const', 0.013}, {'initial_state_engaged', 'true'}, 0.1
    'G8', 1, 0, 2, 0, {'const', 100}, {'const', 0.004}, {'initial_state_engaged', 'true'}, 0.5
    };
base = {'model', 'sdl.enum.dog_clutch_model.clutch'};
for k = 1:size(tests, 1)
    [name, jh, wh, jr, wr, tau, z, params, t_end] = tests{k, :};
    all_params = [base, params];
    model = 'fc_probe_model2';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block([R 'Inertia'], [model '/JH'], 'inertia', num2str(jh, 17), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh, 17));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', num2str(jr, 17), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wr, 17));
    h = ports(model, 'JH').LConn(1);
    r = ports(model, 'JR').LConn(1);
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], all_params{:});
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    link(model, h, ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), r);
    signal(model, 'Tau', tau);
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src']);
    link(model, ports(model, 'Tau').RConn(1), ports(model, 'Src').RConn(1));
    link(model, ports(model, 'Src').LConn(1), h);
    link(model, ports(model, 'Src').RConn(2), ref);
    signal(model, 'Z', z);
    link(model, ports(model, 'Z').RConn(1), ports(model, 'D').LConn(1));
    sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
    add_block(sensor, [model '/SH']);
    add_block(sensor, [model '/SR']);
    link(model, ports(model, 'SH').LConn(1), h);
    link(model, ports(model, 'SH').RConn(1), ref);
    link(model, ports(model, 'SR').LConn(1), r);
    link(model, ports(model, 'SR').RConn(1), ref);
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'D').RConn(1), 2);
    add_output(model, ports(model, 'SH').RConn(2), 3);
    add_output(model, ports(model, 'SR').RConn(2), 4);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 3001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['fc_' name '.csv']));
        y = out.yout;
        fprintf('%s: 토크 범위 [%.9g, %.9g], 끝 토크 %.9g, 끝 ω_H %.9g ω_R %.9g\n', name, min(y(:, 1)), max(y(:, 1)), ...
            y(end, 1), y(end, 3), y(end, 4));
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

function signal(model, name, spec)
kind = spec{1};
if strcmp(kind, 'const')
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/' name], 'constant', num2str(spec{2}, 17));
elseif strcmp(kind, 'ramp')
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name], 'slope', num2str(spec{2}, 17), 'start_time', '0', 'initial_output', '0');
else
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name], 'slope', num2str(spec{3}, 17), ...
        'start_time', num2str(spec{4}, 17), 'initial_output', num2str(spec{2}, 17));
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
