function fc_probe3(output_folder)
% Dog Clutch "Friction clutch approximation" (conserving) 검은 상자 시험 3: 링 축 힘, 멈춤, 결합 속도 조건.
% 열: 이름, J_H, ω_H0, J_R, ω_R0, τ_H, m, f1, f2, t2, 매개변수, 끝 시각. 출력: [T, X, ω_H, ω_R, v_S, x_S].
%   H1: JH 1 (10), JR 2 (0), m 0.5, F 50: 링 운동 (점성 100), 미끄러짐 토크와 X, 잠김, 앞 멈춤 (13 mm?).
%   H2: H1과 같고 F −50: 뒤 멈춤 (k_t 1e6이면 X = −5e-5).
%   H3: H1과 같고 ω_H0 0.1 (작은 미끄러짐).
%   H4: H1과 같고 radius 100 mm (축 힘에 쓰이는가).
%   H5: H1과 같고 engagement_velocity 1 rad/s (속도 차 10이면 막힘?).
%   H6: H1과 같고 0.1 s에 F −100 (알짜 −50): 빼냄.
%   H7: H1과 같고 direction negative, F −50.
%   H8: H5와 같고 ω_H0 0.5 (속도 조건 안).
%   H9: H1과 같고 transl_stiffness 1e4, transl_damping 10, F 100 (앞 멈춤 침투).
tests = {
    'H1', 1, 10, 2, 0, 0, 0.5, 50, 0, 1, {}, 0.2
    'H2', 1, 10, 2, 0, 0, 0.5, -50, 0, 1, {}, 0.2
    'H3', 1, 0.1, 2, 0, 0, 0.5, 50, 0, 1, {}, 0.2
    'H4', 1, 10, 2, 0, 0, 0.5, 50, 0, 1, {'radius', '100'}, 0.2
    'H5', 1, 10, 2, 0, 0, 0.5, 50, 0, 1, {'engagement_velocity', '1'}, 0.2
    'H6', 1, 10, 2, 0, 0, 0.5, 50, -100, 0.1, {}, 0.2
    'H7', 1, 10, 2, 0, 0, 0.5, -50, 0, 1, {'direction', 'sdl.enum.shift_linkage_direction.negative'}, 0.2
    'H8', 1, 0.5, 2, 0, 0, 0.5, 50, 0, 1, {'engagement_velocity', '1'}, 0.2
    'H9', 1, 10, 2, 0, 0, 0.5, 100, 0, 1, {'transl_stiffness', '1e4', 'transl_damping', '10'}, 0.3
    };
base = {'model', 'sdl.enum.dog_clutch_model.clutch', 'shift_linkage', 'sdl.enum.shift_linkage.conserving'};
for k = 1:size(tests, 1)
    [name, jh, wh, jr, wr, tau, mass, f1, f2, t2, params, t_end] = tests{k, :};
    model = 'fc_probe_model3';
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
    add_block([R 'Inertia'], [model '/JH'], 'inertia', num2str(jh, 17), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh, 17));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', num2str(jr, 17), 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wr, 17));
    h = ports(model, 'JH').LConn(1);
    r = ports(model, 'JR').LConn(1);
    add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
    link(model, h, ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), r);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Tau'], 'constant', num2str(tau, 17), 'constant_unit', 'N*m');
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/TSrc']);
    link(model, ports(model, 'Tau').RConn(1), ports(model, 'TSrc').RConn(1));
    link(model, ports(model, 'TSrc').LConn(1), h);
    link(model, ports(model, 'TSrc').RConn(2), ref);
    s_node = ports(model, 'D').LConn(1);
    add_block([T 'Mass'], [model '/M'], 'mass', num2str(mass, 17), 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
    link(model, ports(model, 'M').LConn(1), s_node);
    add_block('simulink/Sources/Step', [model '/F1'], 'Time', '0', 'Before', '0', 'After', num2str(f1, 17));
    add_block('simulink/Sources/Step', [model '/F2'], 'Time', num2str(t2, 17), 'Before', '0', 'After', num2str(f2, 17));
    add_block('simulink/Math Operations/Add', [model '/FSum'], 'Inputs', '++');
    add_line(model, 'F1/1', 'FSum/1');
    add_line(model, 'F2/1', 'FSum/2');
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', 'N');
    add_line(model, 'FSum/1', 'SPS/1');
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'FS').RConn(1));
    link(model, ports(model, 'FS').LConn(1), s_node);
    link(model, ports(model, 'FS').RConn(2), tref);
    sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor');
    add_block(sensor, [model '/MS']);
    link(model, ports(model, 'MS').LConn(1), s_node);
    link(model, ports(model, 'MS').RConn(1), tref);
    rotational_sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
    add_block(rotational_sensor, [model '/SH']);
    link(model, ports(model, 'SH').LConn(1), h);
    link(model, ports(model, 'SH').RConn(1), ref);
    add_block(rotational_sensor, [model '/SR']);
    link(model, ports(model, 'SR').LConn(1), r);
    link(model, ports(model, 'SR').RConn(1), ref);
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'D').RConn(1), 2);
    add_output(model, ports(model, 'SH').RConn(2), 3);
    add_output(model, ports(model, 'SR').RConn(2), 4);
    add_output(model, ports(model, 'MS').RConn(3), 5);
    add_output(model, ports(model, 'MS').RConn(2), 6);
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 3001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['fc_' name '.csv']));
        y = out.yout;
        fprintf('%s: 끝 T %.6g X %.6g ω_H %.9g ω_R %.9g | X 범위 [%.6g, %.6g] T 범위 [%.6g, %.6g]\n', name, y(end, 1), y(end, 2), ...
            y(end, 3), y(end, 4), min(y(:, 2)), max(y(:, 2)), min(y(:, 1)), max(y(:, 1)));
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
