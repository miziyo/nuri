function dog_probe2(output_folder)
% Dog Clutch Two-mode 2차 시험. 포트: LConn1 = S (입력), LConn2 = H, RConn1 = X (출력), RConn2 = R (1차 시험으로 확인).
% 관성 H (J 1, ω_H0), 관성 R (J 1, 0). S 신호:
%   'step' [t_on, 값]: t_on부터 값.
%   'tri'  [기울기 a, t_peak]: S = a t (t < t_peak), 그 뒤 2 a t_peak − a t (삼각형).
% 시험:
%   G1~G4: 논리, ω_H0 0.4, S = 0.3, 0.5, 0.7, −1 (1 s부터). 어떤 값을 참으로 보는가.
%   H1: PS 방식, ω_H0 0.4, S 삼각형 (기울기 0.01 /s, 꼭짓점 2 s, 최대 0.02). 결합·풂 위치.
%   H2: PS 방식, ω_H0 0.4, S 삼각형 (기울기 10 /s, 꼭짓점 2 s). 단위가 mm가 아닌 수일 때.
%   H3: PS 방식, ω_H0 0.4, S 계단 0.02 (1 s부터): 위치 단위 확인 (m이면 20 mm > 13 mm).
%   H4: PS 방식, ω_H0 0.4, S 계단 0.012 (1 s부터): 12 mm (gap 3 < 12 < gap + h 13).
%   H5: PS 방식, ω_H0 0.4, S 계단 0.004 (1 s부터): 4 mm.
%   H6: PS 방식, ω_H0 0.4, S 계단 0.0029 (1 s부터): 2.9 mm (< gap).
tests = {
    'G1', 0.4, 'step', [1, 0.3], {}, 3
    'G2', 0.4, 'step', [1, 0.5], {}, 3
    'G3', 0.4, 'step', [1, 0.7], {}, 3
    'G4', 0.4, 'step', [1, -1], {}, 3
    'H1', 0.4, 'tri', [0.01, 2], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 4
    'H2', 0.4, 'tri', [10, 2], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 4
    'H3', 0.4, 'step', [1, 0.02], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 3
    'H4', 0.4, 'step', [1, 0.012], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 3
    'H5', 0.4, 'step', [1, 0.004], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 3
    'H6', 0.4, 'step', [1, 0.0029], {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'}, 3
    };
for k = 1:size(tests, 1)
    [name, wh, kind, values, params, t_end] = tests{k, :};
    model = 'dog_probe_model2';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    S = 'fl_lib/Mechanical/Mechanical Sensors/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block([R 'Inertia'], [model '/JH'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wh));
    add_block([R 'Inertia'], [model '/JR'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
    link(model, ports(model, 'JH').LConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ports(model, 'JR').LConn(1));
    if strcmp(kind, 'step')
        add_block('simulink/Sources/Step', [model '/S1'], 'Time', num2str(values(1)), 'Before', '0', 'After', num2str(values(2)));
        add_block('simulink/Sources/Constant', [model '/S2'], 'Value', '0');
    else
        add_block('simulink/Sources/Ramp', [model '/S1'], 'slope', num2str(values(1)), 'start', '0');
        add_block('simulink/Sources/Ramp', [model '/S2'], 'slope', num2str(2 * values(1)), 'start', num2str(values(2)));
    end
    add_block('simulink/Math Operations/Subtract', [model '/Sub']);
    add_line(model, 'S1/1', 'Sub/1');
    add_line(model, 'S2/1', 'Sub/2');
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero');
    add_line(model, 'Sub/1', 'SPS/1');
    link(model, ports(model, 'SPS').RConn(1), ports(model, 'D').LConn(1));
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
    add_block('simulink/Sinks/Out1', [model '/out4'], 'Port', '4');
    add_line(model, 'Sub/1', 'out4/1');
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 4001)', t_end));
    try
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['dog_' name '.csv']));
        y = out.yout;
        changes = find(diff(y(:, 3)) ~= 0);
        text = '';
        for c = changes(:)'
            text = [text sprintf(' [t %.4f S %.6g X %g→%g]', out.tout(c + 1), y(c + 1, 4), y(c, 3), y(c + 1, 3))];
        end
        fprintf('%s: 끝 ω_H %.9g ω_R %.9g X %g;%s\n', name, y(end, 1), y(end, 2), y(end, 3), text);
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
