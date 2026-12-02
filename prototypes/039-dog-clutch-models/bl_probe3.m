function bl_probe3(output_folder)
% Dog Clutch "Dynamic with backlash" (PS 변속 연결) 검은 상자 시험 3 (bl_probe2.m과 같은 모델).
%   M1: engagement_velocity 0.05, ω 0.1, z 램프 0.001 /s, 10 s (결합 순간 속도가 한계 위).
%   M2: M1과 같고 ω 0.02.
%   M3: engagement_velocity 0.05, ω 램프 0 → (0.02 /s), z 0.012 처음부터, 10 s (결합 뒤 속도가 한계를 넘음).
%   M4: z 0.0131 처음부터. M5: z 0.0129 처음부터. M6: z 0.0059 처음부터, 2 s.
%   M7: engagement_velocity 0.05, ω −0.1, z 램프 0.001 /s (음의 속도).
%   M8: engagement_velocity 0.05, ω 0.1, z 0.012 처음부터 (L4 재확인), init_rel_angle 20°.
tests = {
    'M1', 'ramp', 0.001, 'const', 0.1, {'engagement_velocity', '0.05'}, 10
    'M2', 'ramp', 0.001, 'const', 0.02, {'engagement_velocity', '0.05'}, 10
    'M3', 'const', 0.012, 'ramp', 0.02, {'engagement_velocity', '0.05'}, 10
    'M4', 'const', 0.0131, 'const', 0.02, {}, 8
    'M5', 'const', 0.0129, 'const', 0.02, {}, 8
    'M6', 'const', 0.0059, 'const', 0.02, {}, 8
    'M7', 'ramp', 0.001, 'const', -0.1, {'engagement_velocity', '0.05'}, 10
    'M8', 'const', 0.012, 'const', 0.1, {'engagement_velocity', '0.05', 'init_rel_angle', '20'}, 4
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'clutch_stiffness', '100', 'clutch_damping', '1'};
for k = 1:size(tests, 1)
    [name, z_kind, z_value, w_kind, w_value, params, t_end] = tests{k, :};
    all_params = [base, params];
    model = 'bl_probe_model3';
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
