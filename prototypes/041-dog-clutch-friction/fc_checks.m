function fc_checks()
% Friction clutch approximation의 매개변수 검사 (시험 C1~C20). 매개변수마다 0.01 s를 풀어 오류인지 본다.
% PS: 각속도 원천 → 클러치 H, R → 기준, z 상수. conserving: 같은 회전 쪽, S에 질량 0.5 kg과 힘 0.
tests = {
    'C1', 'ps', {'max_torque', '0'}
    'C2', 'ps', {'max_torque', '-1'}
    'C3', 'ps', {'radius', '0'}
    'C4', 'ps', {'ring_hub_gap', '0'}
    'C5', 'ps', {'tooth_height', '0'}
    'C6', 'ps', {'engagement_overlap', '0'}
    'C7', 'ps', {'engagement_overlap', '10'}
    'C8', 'ps', {'engagement_overlap', '12'}
    'C9', 'cons', {'transl_stiffness', '0'}
    'C10', 'cons', {'transl_damping', '0'}
    'C11', 'cons', {'transl_damping', '-1'}
    'C12', 'cons', {'visc_fric_transl', '0'}
    'C13', 'cons', {'visc_fric_transl', '-1'}
    'C14', 'cons', {'engagement_velocity', '0'}
    'C15', 'cons', {'init_pos', '-1', 'init_pos_unit', 'mm'}
    'C16', 'cons', {'init_pos', '13.1', 'init_pos_unit', 'mm'}
    'C17', 'cons', {'init_pos', '13', 'init_pos_unit', 'mm'}
    'C18', 'cons', {'radius', '0'}
    'C19', 'cons', {'engagement_overlap', '0'}
    'C20', 'cons', {'max_torque', 'inf'}
    'C21', 'cons', {'init_pos', '5', 'init_pos_unit', 'mm', 'direction', 'sdl.enum.shift_linkage_direction.negative'}
    'C22', 'cons', {'back_stop', 'false', 'init_pos', '-1', 'init_pos_unit', 'mm'}
    };
for k = 1:size(tests, 1)
    [name, kind, params] = tests{k, :};
    model = 'fc_check_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    T = 'fl_lib/Mechanical/Translational Elements/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    if strcmp(kind, 'ps')
        base = {'model', 'sdl.enum.dog_clutch_model.clutch'};
    else
        base = {'model', 'sdl.enum.dog_clutch_model.clutch', 'shift_linkage', 'sdl.enum.shift_linkage.conserving'};
    end
    all_params = [base, params];
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], all_params{:});
    add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', '1');
    link(model, ports(model, 'JH').LConn(1), ports(model, 'D').LConn(2));
    link(model, ports(model, 'D').RConn(2), ref);
    if strcmp(kind, 'ps')
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Z'], 'constant', '0.008');
        link(model, ports(model, 'Z').RConn(1), ports(model, 'D').LConn(1));
    else
        add_block([T 'Mechanical Translational Reference'], [model '/TRef']);
        add_block([T 'Mass'], [model '/M'], 'mass', '0.5');
        link(model, ports(model, 'M').LConn(1), ports(model, 'D').LConn(1));
    end
    add_block('nesl_utility/PS-Simulink Converter', [model '/XO']);
    add_block('simulink/Sinks/Terminator', [model '/Term']);
    link(model, ports(model, 'D').RConn(1), ports(model, 'XO').LConn(1));
    add_line(model, 'XO/1', 'Term/1');
    set_param(model, 'StopTime', '0.01', 'SimscapeLogType', 'none');
    try
        sim(model);
        fprintf('%s %s: 통과\n', name, strjoin(params, ' '));
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
        end
        fprintf('%s %s: 오류 %s\n', name, strjoin(params, ' '), regexprep(message(1:min(end, 300)), '\s+', ' '));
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
