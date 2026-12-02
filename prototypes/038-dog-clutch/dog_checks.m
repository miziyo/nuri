function dog_checks()
% Rotational / Translational Detent 매개변수 검사를 하나씩 시험한다.
ps = {'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS'};
cases = {
    'a w_threshold 0', {'w_threshold', '0'}
    'b w_threshold -1', {'w_threshold', '-1'}
    'c PS gap 0', [ps, {'ring_hub_gap', '0'}]
    'd PS overlap 0', [ps, {'engagement_overlap', '0'}]
    'e PS overlap 12 > h 10', [ps, {'engagement_overlap', '12'}]
    'f PS h 0', [ps, {'tooth_height', '0'}]
    'g PS overlap 10 = h', [ps, {'engagement_overlap', '10'}]
    'h logic overlap 0 (unused)', {'engagement_overlap', '0'}
    'i w_threshold inf', {'w_threshold', 'inf'}
    };
for k = 1:size(cases, 1)
    model = 'dog_check_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
    add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J']);
    add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J2']);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/C'], 'constant', '0');
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    ref = ports(model, 'Ref').LConn(1);
    add_line(model, ports(model, 'Solver').RConn(1), ref, 'autorouting', 'on');
    params = cases{k, 2};
    message = 'OK';
    try
        add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
        add_line(model, ports(model, 'D').LConn(2), ports(model, 'J').LConn(1), 'autorouting', 'on');
        add_line(model, ports(model, 'D').RConn(2), ports(model, 'J2').LConn(1), 'autorouting', 'on');
        add_line(model, ports(model, 'C').RConn(1), ports(model, 'D').LConn(1), 'autorouting', 'on');
        add_line(model, ports(model, 'Solver').RConn(1), ports(model, 'J').LConn(1), 'autorouting', 'on');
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
