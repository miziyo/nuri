function detent_checks()
% Rotational / Translational Detent 매개변수 검사를 하나씩 시험한다.
tlu = {'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu'};
vec = {'spacing_parameterization', 'sdl.enum.detentSpacing.vector'};
cases = {
    'a vector [-180 0]', 'rot', [vec, {'spacing_vector', '[-180, 0]'}]
    'b vector [30 -40] unsorted', 'rot', [vec, {'spacing_vector', '[30, -40]'}]
    'c tlu span 10 > sep 8', 'rot', [tlu, vec, {'spacing_vector', '[0, 8]'}]
    'c2 tlu span 10, regular 40', 'rot', [tlu, {'num_detents', '40'}]
    'c3 peak W 5, regular 72 (sep 5)', 'rot', {'num_detents', '72'}
    'c4 peak W 5, vector [0 5]', 'rot', [vec, {'spacing_vector', '[0, 5]'}]
    'c5 peak W 5, vector [-178 178] (wrap sep 4)', 'rot', [vec, {'spacing_vector', '[-178, 178]'}]
    'd num_detents 0', 'rot', {'num_detents', '0'}
    'e num_detents 2.5', 'rot', {'num_detents', '2.5'}
    'f friction_ratio 0', 'rot', {'friction_ratio', '0'}
    'f2 friction_ratio -0.1', 'rot', {'friction_ratio', '-0.1'}
    'g rel_phi not increasing', 'rot', [tlu, {'rel_phi_vector', '[-5, -3, -3, 5]', 'torque_vector', '[0, 1, 1, 0]'}]
    'h tlu 2 points smooth', 'rot', [tlu, {'rel_phi_vector', '[-5, 5]', 'torque_vector', '[-1, 1]', 'interp_method', 'simscape.enum.interpolation.smooth'}]
    'h2 tlu 2 points linear', 'rot', [tlu, {'rel_phi_vector', '[-5, 5]', 'torque_vector', '[-1, 1]'}]
    'h3 tlu 3 points smooth', 'rot', [tlu, {'rel_phi_vector', '[-5, 0, 5]', 'torque_vector', '[-1, 0, 1]', 'interp_method', 'simscape.enum.interpolation.smooth'}]
    'h4 tlu length mismatch', 'rot', [tlu, {'rel_phi_vector', '[-5, 0, 5]', 'torque_vector', '[-1, 1]'}]
    'i peak_torque 0', 'rot', {'peak_torque', '0'}
    'i2 peak_torque -1', 'rot', {'peak_torque', '-1'}
    'j width 0', 'rot', {'width', '0'}
    'j2 width 360', 'rot', {'width', '360'}
    'k w_thr 0', 'rot', {'w_thr', '0'}
    'l mu_visc -0.1', 'rot', {'mu_visc', '-0.1'}
    'l2 mu_visc 0', 'rot', {'mu_visc', '0'}
    'm tlu all zero torque', 'rot', [tlu, {'rel_phi_vector', '[-5, 5]', 'torque_vector', '[0, 0]'}]
    'n phi0 400', 'rot', {'phi0', '400'}
    'T1 width 0', 'trans', {'width', '0'}
    'T2 peak -1', 'trans', {'peak_force', '-1'}
    'T3 v_thr 0', 'trans', {'v_thr', '0'}
    'T4 tlu not increasing', 'trans', {'parameterization', 'sdl.enum.translationalDetentParameterization.tlu', 'rel_x_vector', '[-15, -10, -10, 15]', 'force_vector', '[0, 1, 1, 0]'}
    'T5 mu_visc -1', 'trans', {'mu_visc', '-1'}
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
