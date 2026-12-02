function cons_probe5(output_folder)
% Dog Clutch "Dynamic with backlash" (conserving) 검은 상자 시험 5: 매개변수 검사.
% 열: 이름, f0, ω, 질량, 매개변수, 끝 시각, 직선 스프링, f1.
tests = {
    'Q1', 50, 0, 0, {'radius', '0'}, 0.05, 0, 0
    'Q2', 50, 0, 0, {'fric_coeff', '-0.1'}, 0.05, 0, 0
    'Q3', 50, 0, 0, {'fric_coeff', '0'}, 0.05, 0, 0
    'Q4', 50, 0, 0, {'transl_stiffness', '0'}, 0.05, 0, 0
    'Q5', 50, 0, 0, {'transl_damping', '0'}, 0.05, 0, 0
    'Q6', 50, 0, 0, {'visc_fric_transl', '0'}, 0.05, 0, 0
    'Q7', 50, 0, 0, {'engagement_velocity', '0'}, 0.05, 0, 0
    'Q8', 50, 0, 0, {'engagement_velocity', '-1'}, 0.05, 0, 0
    'Q9', 50, 0, 0, {'ring_hub_gap', '0'}, 0.05, 0, 0
    'Q10', 50, 0, 0, {'tooth_height', '0'}, 0.05, 0, 0
    'Q11', -50, 0, 0, {'back_stop', 'false', 'init_pos', '-1'}, 0.05, 0, 0
    'Q12', 50, 0, 0, {'init_pos', '-1'}, 0.05, 0, 0
    'Q13', 50, 0, 0, {'init_pos', '20'}, 0.05, 0, 0
    'Q14', 50, 0, 0, {'visc_fric_transl', '-1'}, 0.05, 0, 0
    };
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'shift_linkage', 'sdl.enum.shift_linkage.conserving', ...
    'clutch_stiffness', '100', 'clutch_damping', '1'};
for k = 1:size(tests, 1)
    [name, force, w, mass, params, t_end, spring, slope] = tests{k, :};
    model = 'cons_probe_model5';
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
