function fc_probe1(output_folder)
% Dog Clutch "Friction clutch approximation" (PS 변속 연결) 검은 상자 시험 1.
% 모델: 각속도 원천 (ω 상수 또는 램프) → 토크 센서 → 클러치 H, 클러치 R → 기준. S = z [m] (상수 또는 램프).
% 출력: [센서 토크, X, z, ω].
% 시험 (기본값: max_torque 1000, radius 50 mm, h 10 mm, gap 3 mm, ov 3 mm):
%   F1: z 램프 0.01 m/s, ω 1, 1.5 s: 미끄러짐 토크와 z의 관계 (시작 위치, 기울기, 최대).
%   F2: F1과 같고 ω −1.
%   F3: F1과 같고 ω 0.01 (작은 미끄러짐 속도: 매끄럽게 한 부호 함수?).
%   F4: F1과 같고 ω 10.
%   F5: z 0.013 상수, ω 램프 0.5 rad/s², 2 s, initial_state_engaged true: 잠김에서 시작.
%   F6: F1과 같고 max_torque 500.
%   F7: F1과 같고 radius 100 mm.
%   F8: F1과 같고 tooth_height 20 mm, 2.5 s.
%   F9: F1과 같고 engagement_overlap 1 mm.
%   F10: F1과 같고 ω 0.001.
tests = {
    'F1', 'ramp', 0.01, 'const', 1, {}, 1.5
    'F2', 'ramp', 0.01, 'const', -1, {}, 1.5
    'F3', 'ramp', 0.01, 'const', 0.01, {}, 1.5
    'F4', 'ramp', 0.01, 'const', 10, {}, 1.5
    'F5', 'const', 0.013, 'ramp', 0.5, {'initial_state_engaged', 'true'}, 2
    'F6', 'ramp', 0.01, 'const', 1, {'max_torque', '500'}, 1.5
    'F7', 'ramp', 0.01, 'const', 1, {'radius', '100'}, 1.5
    'F8', 'ramp', 0.01, 'const', 1, {'tooth_height', '20'}, 2.5
    'F9', 'ramp', 0.01, 'const', 1, {'engagement_overlap', '1'}, 1.5
    'F10', 'ramp', 0.01, 'const', 0.001, {}, 1.5
    };
base = {'model', 'sdl.enum.dog_clutch_model.clutch'};
for k = 1:size(tests, 1)
    [name, z_kind, z_value, w_kind, w_value, params, t_end] = tests{k, :};
    all_params = [base, params];
    model = 'fc_probe_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], all_params{:});
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/Src']);
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    signal(model, 'W', w_kind, w_value);
    link(model, ports(model, 'W').RConn(1), ports(model, 'Src').RConn(1));
    link(model, ports(model, 'Src').RConn(2), ref);
    link(model, ports(model, 'Src').LConn(1), ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ref);
    signal(model, 'Z', z_kind, z_value);
    link(model, ports(model, 'Z').RConn(1), ports(model, 'D').LConn(1));
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'D').RConn(1), 2);
    add_output(model, ports(model, 'Z').RConn(1), 3);
    add_output(model, ports(model, 'W').RConn(1), 4);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 3001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['fc_' name '.csv']));
        y = out.yout;
        fprintf('%s: 토크 범위 [%.9g, %.9g], 끝 토크 %.9g, X 끝 %.6g\n', name, min(y(:, 1)), max(y(:, 1)), y(end, 1), y(end, 2));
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

% 'const' 값, 또는 'ramp' 기울기 (0에서 시작)인 물리 신호 원천을 만든다.
function signal(model, name, kind, value)
if strcmp(kind, 'const')
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/' name], 'constant', num2str(value, 17));
else
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name], 'slope', num2str(value, 17), 'start_time', '0', 'initial_output', '0');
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
