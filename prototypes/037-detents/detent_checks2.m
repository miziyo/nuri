function detent_checks2()
% Rotational / Translational Detent 매개변수 검사를 하나씩 시험한다.
tlu = {'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu'};
vec = {'spacing_parameterization', 'sdl.enum.detentSpacing.vector'};
cases = {
    'o torque mode with 2-point table', 'rot', {'rel_phi_vector', '[-5, 5]', 'torque_vector', '[-1, 1]'}
    'o2 regular with bad vector', 'rot', {'spacing_vector', '[30, -40]', 'num_detents', '2'}
    'o3 vector with num_detents 0', 'rot', [vec, {'num_detents', '0'}]
    'o4 tlu with peak 0', 'rot', [tlu, {'peak_torque', '0', 'width', '0'}]
    };
for k = 1:size(cases, 1)
    model = 'detent_check_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    if strcmp(cases{k, 2}, 'rot')
        add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
        add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J']);
        block = 'sdl_lib/Brakes & Detents/Rotational/Rotational Detent';
        mass_port = 'J';
    else
        add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/Ref']);
        add_block('fl_lib/Mechanical/Translational Elements/Mass', [model '/J']);
        block = 'sdl_lib/Brakes & Detents/Translational/Translational Detent';
        mass_port = 'J';
    end
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    ref = ports(model, 'Ref').LConn(1);
    add_line(model, ports(model, 'Solver').RConn(1), ref, 'autorouting', 'on');
    params = cases{k, 3};
    message = 'OK';
    try
        add_block(block, [model '/D'], params{:});
        add_line(model, ports(model, 'D').LConn(1), ports(model, mass_port).LConn(1), 'autorouting', 'on');
        add_line(model, ports(model, 'D').RConn(1), ref, 'autorouting', 'on');
        set_param(model, 'StopTime', '0.01', 'SimscapeLogType', 'none');
        sim(model);
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
            for d = 1:numel(ex.cause{c}.cause)
                message = [message ' | ' ex.cause{c}.cause{d}.message];
            end
        end
    end
    message = regexprep(message, '\s+', ' ');
    fprintf('%s: %s\n', cases{k, 1}, message);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end
