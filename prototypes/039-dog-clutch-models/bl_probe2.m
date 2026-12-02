function bl_probe2(output_folder)
% Dog Clutch "Dynamic with backlash" (PS 변속 연결) 검은 상자 시험 2 (bl_probe1.m과 같은 모델).
% z 'tri' [기울기, 꼭짓점 시각]: 삼각형. 공통: stiffness 100, damping 1, backlash 10°, 이빨 6.
%   L1: overlap 1 mm, z 램프 0.001 /s, ω 0.02 (결합 위치가 gap + overlap인가).
%   L2: gap 2 mm, 같은 램프.
%   L3: z 삼각형 (0.001 /s, 꼭짓점 10 s), ω 0.02, 20 s: 풂 위치.
%   L4: engagement_velocity 0.05, ω 0.1, z 0.012: 결합 막힘. L5: 같은 조건 ω 0.02.
%   L6: z 0.02 (X 상한), L7: z −0.001 (X 하한).
%   L8: ω 0.2, z 램프 0.002 /s (결합 시각에 감은 각이 음수).
%   L9: h 20 mm, z 램프 0.001 /s, 25 s: 결합 위치와 X 상한.
tests = {
    'L1', 'ramp', 0.001, 'const', 0.02, {'engagement_overlap', '1'}, 13
    'L2', 'ramp', 0.001, 'const', 0.02, {'ring_hub_gap', '2'}, 13
    'L3', 'tri', [0.001, 10], 'const', 0.02, {}, 20
    'L4', 'const', 0.012, 'const', 0.1, {'engagement_velocity', '0.05'}, 4
    'L5', 'const', 0.012, 'const', 0.02, {'engagement_velocity', '0.05'}, 8
    'L6', 'const', 0.02, 'const', 0.02, {}, 2
    'L7', 'const', -0.001, 'const', 0.02, {}, 2
    'L8', 'ramp', 0.002, 'const', 0.2, {}, 5
    'L9', 'ramp', 0.001, 'const', 0.02, {'tooth_height', '20'}, 25
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'clutch_stiffness', '100', 'clutch_damping', '1'};
for k = 1:size(tests, 1)
    [name, z_kind, z_value, w_kind, w_value, params, t_end] = tests{k, :};
    all_params = [base, params];
    model = 'bl_probe_model2';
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
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['bl_' name '.csv']));
        y = out.yout;
        fprintf('%s: 토크 범위 [%.6g, %.6g], 끝 토크 %.9g, X 끝 %.6g\n', name, min(y(:, 1)), max(y(:, 1)), y(end, 1), y(end, 2));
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
elseif strcmp(kind, 'ramp')
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name], 'slope', num2str(value, 17), 'start_time', '0', 'initial_output', '0');
else
    % 삼각형: 램프 (기울기 a, 0 s) − 램프 (기울기 2a, 꼭짓점). 결과는 PS Subtract의 출력이고 이름 name의 블록이다.
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name 'a'], 'slope', num2str(value(1), 17), 'start_time', '0', 'initial_output', '0');
    add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/' name 'b'], 'slope', num2str(2 * value(1), 17), 'start_time', num2str(value(2), 17), 'initial_output', '0');
    add_block('fl_lib/Physical Signals/Functions/PS Subtract', [model '/' name]);
    link(model, ports(model, [name 'a']).RConn(1), ports(model, name).LConn(1));
    link(model, ports(model, [name 'b']).RConn(1), ports(model, name).LConn(2));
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
