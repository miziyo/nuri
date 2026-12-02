function bl_probe5(output_folder)
% Dog Clutch "Dynamic with backlash" (PS) 검은 상자 시험 5: max_torque 제한과 매개변수 검사.
%   P1: 기본 강성 1e7, 감쇠 100, z 0.012, ω 0.01, 10 s: 토크가 max_torque 1000에서 잘리는가.
%   P2: backlash 0.  P3: backlash 60° (= 2π/N).  P4: backlash 70°.  P5: stiffness 0.  P6: n_teeth 1.
%   P7: max_torque 10 (k 100, ω 0.1): 잘림 확인.  P8: radius 0.  P9: engagement_overlap 0.  P10: overlap 8 mm (> h − ?).
tests = {
    'P1', 'const', 0.012, 'const', 0.01, {'clutch_stiffness', '1e7', 'clutch_damping', '100'}, 10
    'P2', 'const', 0.012, 'const', 0.1, {'clutch_backlash', '0'}, 2
    'P3', 'const', 0.012, 'const', 0.1, {'clutch_backlash', '60'}, 2
    'P4', 'const', 0.012, 'const', 0.1, {'clutch_backlash', '70'}, 2
    'P5', 'const', 0.012, 'const', 0.1, {'clutch_stiffness', '0'}, 2
    'P6', 'const', 0.012, 'const', 0.1, {'n_teeth', '1'}, 8
    'P7', 'const', 0.012, 'const', 0.1, {'max_torque', '10'}, 8
    'P8', 'const', 0.012, 'const', 0.1, {'radius', '0'}, 2
    'P9', 'ramp', 0.001, 'const', 0.02, {'engagement_overlap', '0'}, 13
    'P10', 'ramp', 0.001, 'const', 0.02, {'engagement_overlap', '8'}, 13
    'P11', 'ramp', 0.001, 'const', 0.02, {'engagement_overlap', '12'}, 15
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash'};
for k = 1:size(tests, 1)
    [name, z_kind, z_value, w_kind, w_value, params, t_end] = tests{k, :};
    all_params = [base, {'clutch_stiffness', '100', 'clutch_damping', '1'}, params];
    model = 'bl_probe_model';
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
