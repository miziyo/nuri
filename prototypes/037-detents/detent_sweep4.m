function detent_sweep4(output_folder)
% H: 회전 표 (끝 값이 0이 아님) 외삽. I: 회전 표 방식의 마찰 기준. J: 직선 Detent 곡선. K: 직선 Detent 마찰.
tests = {
    'Q', 'rot', {'mu_visc', '0', 'friction_ratio', '0', 'phi0', '-200', 'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu', 'num_detents', '3', 'rel_phi_vector', '[-5, -3, 3, 5]', 'torque_vector', '[-0.3, -0.1, 0.1, 0.4]'}, 'const', '25*pi/180', 16
    'R', 'rot', {'mu_visc', '0', 'friction_ratio', '0', 'phi0', '-200', 'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu', 'num_detents', '3', 'interp_method', 'simscape.enum.interpolation.smooth'}, 'const', '25*pi/180', 16
    'U', 'rot', {'mu_visc', '0', 'friction_ratio', '0', 'phi0', '-200', 'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu', 'spacing_parameterization', 'sdl.enum.detentSpacing.vector', 'spacing_vector', '[-40, 0, 30, 85]', 'rel_phi_vector', '[-5, -3, 3, 5]', 'torque_vector', '[-0.3, -0.1, 0.1, 0.4]', 'interp_method', 'simscape.enum.interpolation.smooth'}, 'const', '25*pi/180', 16
    'T', 'trans', {'mu_visc', '0', 'friction_ratio', '0', 'init_pos', '-40', 'parameterization', 'sdl.enum.translationalDetentParameterization.tlu', 'rel_x_vector', '[-15, -10, 10, 15]', 'force_vector', '[-3, -1, 1, 4]', 'interp_method', 'simscape.enum.interpolation.smooth'}, 'const', '0.01', 8
    };
for k = 1:size(tests, 1)
    model = 'detent_sweep_model4';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    if strcmp(tests{k, 2}, 'rot')
        E = 'fl_lib/Mechanical/Rotational Elements/';
        add_block([E 'Mechanical Rotational Reference'], [model '/Ref']);
        source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source';
        sensor = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor';
        block = 'sdl_lib/Brakes & Detents/Rotational/Rotational Detent';
    else
        E = 'fl_lib/Mechanical/Translational Elements/';
        add_block([E 'Mechanical Translational Reference'], [model '/Ref']);
        source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source';
        sensor = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Force Sensor';
        block = 'sdl_lib/Brakes & Detents/Translational/Translational Detent';
    end
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    if strcmp(tests{k, 4}, 'ramp')
        add_block('fl_lib/Physical Signals/Sources/PS Ramp', [model '/W'], 'slope', tests{k, 5}, 'start_time', '0', 'initial_output', ['-5*' tests{k, 5}]);
    else
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/W'], 'constant', tests{k, 5});
    end
    add_block(source, [model '/Src']);
    add_block(sensor, [model '/TS']);
    params = tests{k, 3};
    add_block(block, [model '/D'], params{:});
    link(model, ports(model, 'W').RConn(1), ports(model, 'Src').RConn(1));
    link(model, ports(model, 'Src').RConn(2), ref);
    link(model, ports(model, 'Src').LConn(1), ports(model, 'TS').LConn(1));
    link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(1));
    link(model, ports(model, 'D').RConn(1), ref);
    add_output(model, ports(model, 'TS').RConn(2), 1);
    add_output(model, ports(model, 'W').RConn(1), 2);
    t_end = tests{k, 6};
    set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
        'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 16001)', t_end));
    out = sim(model);
    writematrix([out.tout(:), out.yout], fullfile(output_folder, ['detent_' tests{k, 1} '.csv']));
    fprintf('%s: max |T| %.6f\n', tests{k, 1}, max(abs(out.yout(:, 1))));
    close_system(model, 0);
end
end
function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_two_port(model, path, name, parameters, r_port, c_port)
add_block(path, [model '/' name], parameters{:});
link(model, ports(model, name).LConn(1), r_port);
link(model, ports(model, name).RConn(1), c_port);
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end

% 사인 신호 bias + amplitude sin(2 pi f t + phase)를 만든다. unit은 물리 단위다.
function add_sine(model, name, amplitude, bias, frequency_hz, phase, unit)
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/' name], 'amplitude', amplitude, ...
    'amplitude_unit', unit, 'bias', bias, 'bias_unit', unit, 'frequency_SI', frequency_hz, 'phase', phase);
end

% 원천 블록의 R을 port에, C를 기준에 이어 port 쪽에 양의 토크 (힘)를 준다 (031과 같은 연결).
function add_source(model, path, name, port, ref, signal)
add_block(path, [model '/' name]);
link(model, ports(model, signal).RConn(1), ports(model, name).RConn(1));
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(2), ref);
end

function add_sensor(model, path, name, port, ref, first_output)
add_block(path, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), first_output);
end

