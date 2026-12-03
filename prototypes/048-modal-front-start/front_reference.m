function front_reference(output_folder)
% 048 벤치마크 기준값 (benchmarks/data/modal_probe_F*.csv): 머리글과 기록 1001개.
% 048 시험: Modal Dog Clutch 링이 앞 멈춤 (X0 = gap + h = 13 mm)에서 시작할 때 Simscape 동작.
% 열: 이름, J_H, ω_H0, J_R, ω_R0, τ_H, m, f1, f2, t2, 매개변수, 끝 시각, 모델.
%   F0: 힘 0.  FN: −50 N (당김).  FP: +50 N (밂).  FW: Δω 1 rad/s, 힘 0.  FWN: Δω 1 rad/s, −50 N.
%   FIN: X0 = 13 mm − 1 µm, −50 N.  FMID: X0 12 mm, −50 N (기준).  FN5: −5 N (작은 당김).
%   BN, CN: backlash, clutch 모델에서 X0 13 mm, −50 N.
dm = 'sdl.enum.dog_clutch_model.dynamicmodal';
tests = {
    'FA', 0.01, 0, 0.02, 0, 0, 0.5, -50, 0, 1, {'init_pos', '13', 'init_pos_unit', 'mm'}, 0.05, dm
    'FB', 0.01, 0, 0.02, 0, 0, 0.5, -5, 0, 1, {'init_pos', '13', 'init_pos_unit', 'mm'}, 0.05, dm
    'FC', 0.01, 0, 0.02, 0, 0, 0.5, 50, 0, 1, {'init_pos', '13', 'init_pos_unit', 'mm'}, 0.05, dm
    'FD', 0.01, 0, 0.02, 0, 0, 0.5, -50, 0, 1, {'init_pos', '13', 'init_pos_unit', 'mm', 'f_tol', '100'}, 0.01, dm
    'FE', 0.01, 0, 0.02, 0, 0, 0.5, 50, 0, 1, {'init_pos', '-13', 'init_pos_unit', 'mm', 'direction', 'sdl.enum.shift_linkage_direction.negative'}, 0.01, dm
    'FF', 0.01, 0, 0.02, 0, 0, 0.5, -50, 0, 1, {'init_pos', '15', 'init_pos_unit', 'mm', 'ring_hub_gap', '5', 'ring_hub_gap_unit', 'mm'}, 0.01, dm
    'FG', 0.01, 0, 0.02, 0, 0, 0.5, -50, 0, 1, {'init_pos', '13', 'init_pos_unit', 'mm', 'v_tol', '0'}, 0.01, dm
    'FH', 0.01, 0, 0.02, 0, 0, 0.5, -50, 0, 1, {'init_pos', '12.999', 'init_pos_unit', 'mm'}, 0.05, dm
    };
for k = 1:size(tests, 1)
    [name, jh, wh, jr, wr, tau, mass, f1, f2, t2, params, t_end, clutch_model] = tests{k, :};
    base = {'model', clutch_model, 'shift_linkage', 'sdl.enum.shift_linkage.conserving'};
    model = 'front_reference_model';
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
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 1001)', t_end));
    try
        out = sim(model);
        table = array2table([out.tout(:), out.yout(:, 1:4)], 'VariableNames', {'t_s', 'torque', 'x', 'w_h', 'w_r'});
        writetable(table, fullfile(output_folder, ['modal_probe_' name '.csv']));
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
