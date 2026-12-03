function double_lock(torque)
% 병렬 잠김 클러치 시험: Fundamental Friction Clutch 둘을 관성 JA 0.05 (5 rad/s)와 JB 0.1 (5 rad/s) 사이에 병렬로 두고
% 둘 다 처음 잠김으로 한다. 토크 원천 τ = 계단 0.2 s 20 N·m (A − 기준), 감쇠 0.3 (B − 기준).
% Logic-Controlled Clutch 둘 (E = 1). 클러치 1: t_f 10, t_s 12. 클러치 2: t_f 15, t_s 18. 합 한계 30 > 20 × (JB/(JA+JB)) 이므로 둘이 나누면 잠김이 유지될 수 있다.
model = 'double_lock_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
R = 'fl_lib/Mechanical/Rotational Elements/';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '5');
add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.1', 'w_specify', 'on', 'w_priority', 'High', 'w', '5');
a = ports(model, 'JA').LConn(1);
b = ports(model, 'JB').LConn(1);
add_block([R 'Rotational Damper'], [model '/DB'], 'D', '0.3');
link(model, ports(model, 'DB').LConn(1), b);
link(model, ports(model, 'DB').RConn(1), ref);
limits = [10 12; 15 18];
for c = 1:2
    clutch = ['C' num2str(c)];
    add_block(sprintf('sdl_lib/Clutches/Logic-Controlled\nClutch'), [model '/' clutch], 't_friction', num2str(limits(c, 1)), ...
        't_locked', num2str(limits(c, 2)), 'initial_state_locked', 'sdl.enum.initial_lock.locked');
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/E' num2str(c)], 'constant', '1');
    link(model, ports(model, ['E' num2str(c)]).RConn(1), ports(model, clutch).LConn(1));
    link(model, ports(model, clutch).LConn(2), a);
    link(model, ports(model, clutch).RConn(1), b);
end
add_block('simulink/Sources/Step', [model '/TauStep'], 'Time', '0.2', 'Before', '0', 'After', num2str(torque));
add_block('nesl_utility/Simulink-PS Converter', [model '/TauPS'], 'FilteringAndDerivatives', 'zero');
add_line(model, 'TauStep/1', 'TauPS/1');
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/TS']);
link(model, ports(model, 'TauPS').RConn(1), ports(model, 'TS').RConn(1));
link(model, ports(model, 'TS').LConn(1), a);
link(model, ports(model, 'TS').RConn(2), ref);
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-8', 'AbsTol', '1e-10', 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'ReturnWorkspaceOutputs', 'on');
try
    out = sim(model);
    simlog = out.simlog;
    for c = 1:2
        node = simlog.(['C' num2str(c)]).fundamental_clutch;
        fprintf('C%d 변수: %s\n', c, strjoin(node.childIds, ', '));
        t = node.S.series.time;
        for s = [0.1 0.3 0.6 1.0]
            [~, index] = min(abs(t - s));
            fprintf('  t %.2f: S %.4g M %.4g torque %.6g\n', s, pick(node.S, index), pick(node.M, index), pick(node.torque, index));
        end
    end
    t = simlog.JA.w.series.time;
    fprintf('끝 ω_A %.9g ω_B %.9g\n', pick(simlog.JA.w, 0), pick(simlog.JB.w, 0));
catch ex
    message = ex.message;
    for c = 1:numel(ex.cause)
        message = [message ' | ' ex.cause{c}.message];
    end
    fprintf('실패: %s\n', regexprep(message, '\s+', ' '));
end
close_system(model, 0);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function value = pick(node, index)
values = node.series.values;
if index == 0
    index = numel(values);
end
value = values(index);
end
