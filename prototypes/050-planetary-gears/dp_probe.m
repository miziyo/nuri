function result = dp_probe(mode, dp_params, assembly)
% 050 시험: Double-Pinion Planetary Gear의 포트와 내부 구성을 정한다.
% mode 'ports': 이상 기어의 L1, L2에 속도를 주고 R1의 속도를 잰다. 열: t, ω_L1, ω_L2, ω_R1.
% mode 'compare': 블록과 부품 조립 (Sun-Planet, Planet-Planet, Ring-Planet)을 같은 속도로 구동하고
%   S, C의 토크 차이를 돌려준다. assembly는 구조체 (g_sp, r_pp, g_rp, sp, pp, rp 매개변수 셀).
% 포트 배치: C = L1, S = L2, R = R1 ('ports' 결과로 확인. 아래 dp_ports).
lib = 'sdl_lib';
load_system(lib);
load_system('fl_lib');
load_system('nesl_utility');
model = 'dp_probe_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
R = 'fl_lib/Mechanical/Rotational Elements/';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
dp = find_block(lib, 'Double-Pinion');
add_block(dp, [model '/G'], dp_params{:});
p = ports(model, 'G');
if strcmp(mode, 'ports')
    drive(model, 'A', p.LConn(1), '2*sin(2*pi*u)', ref);
    drive(model, 'B', p.LConn(2), '0.3+0*u', ref);
    torque(model, 'K', p.RConn(1), 1, ref);
    sense(model, 'W3', p.RConn(1), ref);
    out = run(model, 2);
    t = out.tout;
    result = [t, get_out(out, 'WA', t), get_out(out, 'WB', t), get_out(out, 'W3', t)];
    close_system(model, 0);
    return
end
g = dp_ports(p);
free = strcmp(mode, 'free');
if free
    % 'free': 세 포트 모두 토크로 구동하고 각속도를 비교한다 (관성 옵션 시험).
    torque(model, 'A', g.S, 0.2, ref);
    torque(model, 'B', g.C, 0.1, ref);
    torque(model, 'K', g.R, -0.05, ref);
    sense(model, 'WA', g.S, ref);
    sense(model, 'WB', g.C, ref);
    sense(model, 'WK', g.R, ref);
else
    drive(model, 'A', g.S, '2*sin(2*pi*u)+0.1', ref);
    drive(model, 'B', g.C, '0.3+0*u', ref);
    torque(model, 'K', g.R, 1, ref);
end
% 부품 조립: 해 S2, 운반대 C2, 링 R2, 안쪽 유성 Pi, 바깥 유성 Po.
add_block(find_block(lib, 'Sun-Planet'), [model '/SP'], 'ratio', num2str(assembly.g_sp, 17), assembly.sp{:});
add_block(find_block(lib, 'Planet-Planet'), [model '/PP'], 'ratio', num2str(assembly.r_pp, 17), assembly.pp{:});
add_block(find_block(lib, 'Ring-Planet'), [model '/RP'], 'ratio', num2str(assembly.g_rp, 17), assembly.rp{:});
sp = ports(model, 'SP');
pp = ports(model, 'PP');
rp = ports(model, 'RP');
% Sun-Planet: L C, R P, S. Planet-Planet: L C, R Po, Pi. Ring-Planet: L C, P, R R.
link(model, sp.LConn(1), pp.LConn(1));
link(model, sp.LConn(1), rp.LConn(1));
link(model, sp.RConn(1), pp.RConn(2));
link(model, pp.RConn(1), rp.LConn(2));
if isfield(assembly, 'inertia')
    % 관성 값: [해, 운반대, 링, 안쪽 유성, 바깥 유성]. 0이면 두지 않는다.
    nodes = {sp.RConn(2), sp.LConn(1), rp.RConn(1), sp.RConn(1), pp.RConn(1)};
    for n = 1:5
        if assembly.inertia(n) > 0
            add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J' num2str(n)], 'inertia', num2str(assembly.inertia(n), 17));
            link(model, ports(model, ['J' num2str(n)]).LConn(1), nodes{n});
        end
    end
end
if free
    torque(model, 'A2', sp.RConn(2), 0.2, ref);
    torque(model, 'B2', sp.LConn(1), 0.1, ref);
    torque(model, 'K2', rp.RConn(1), -0.05, ref);
    sense(model, 'WA2', sp.RConn(2), ref);
    sense(model, 'WB2', sp.LConn(1), ref);
    sense(model, 'WK2', rp.RConn(1), ref);
else
    drive(model, 'A2', sp.RConn(2), '2*sin(2*pi*u)+0.1', ref);
    drive(model, 'B2', sp.LConn(1), '0.3+0*u', ref);
    torque(model, 'K2', rp.RConn(1), 1, ref);
end
stop_time = 2;
if isfield(assembly, 'stop_time')
    stop_time = assembly.stop_time;
end
out = run(model, stop_time);
t = out.tout;
if free
    result = [t, get_out(out, 'WA', t), get_out(out, 'WB', t), get_out(out, 'WK', t), ...
        get_out(out, 'WA2', t), get_out(out, 'WB2', t), get_out(out, 'WK2', t)];
else
    result = [t, get_out(out, 'TA', t), get_out(out, 'TB', t), get_out(out, 'TA2', t), get_out(out, 'TB2', t)];
end
close_system(model, 0);
end

function g = dp_ports(p)
g = struct('C', p.LConn(1), 'S', p.LConn(2), 'R', p.RConn(1));
end

function b = find_block(lib, name)
names = find_system(lib, 'LookUnderMasks', 'all', 'RegExp', 'on', 'Name', ['^' name]);
b = names{1};
end

function out = run(model, stop_time)
set_param(model, 'StopTime', num2str(stop_time), 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'MaxStep', '1e-3', 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
set_param([model '/Solver'], 'UseLocalSolver', 'off');
out = sim(model);
end

function torque(model, tag, port, value, ref)
S = 'fl_lib/Mechanical/Mechanical Sources/';
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Tau' tag], 'constant', num2str(value, 17), 'constant_unit', 'N*m');
add_block([S 'Ideal Torque Source'], [model '/TSrc' tag]);
link(model, ports(model, ['Tau' tag]).RConn(1), ports(model, ['TSrc' tag]).RConn(1));
link(model, ports(model, ['TSrc' tag]).LConn(1), port);
link(model, ports(model, ['TSrc' tag]).RConn(2), ref);
end

function sense(model, tag, port, ref)
M = 'fl_lib/Mechanical/Mechanical Sensors/';
add_block([M 'Ideal Rotational Motion Sensor'], [model '/MS' tag]);
link(model, ports(model, ['MS' tag]).LConn(1), port);
link(model, ports(model, ['MS' tag]).RConn(1), ref);
out_signal(model, tag, ports(model, ['MS' tag]).RConn(2));
end

function drive(model, tag, port, expr, ref)
S = 'fl_lib/Mechanical/Mechanical Sources/';
M = 'fl_lib/Mechanical/Mechanical Sensors/';
add_block('simulink/Sources/Clock', [model '/Clk' tag]);
add_block('simulink/User-Defined Functions/Fcn', [model '/F' tag], 'Expression', expr);
add_line(model, ['Clk' tag '/1'], ['F' tag '/1']);
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS' tag], 'FilteringAndDerivatives', 'zero', 'Unit', 'rad/s');
add_line(model, ['F' tag '/1'], ['SPS' tag '/1']);
add_block([S 'Ideal Angular Velocity Source'], [model '/V' tag]);
link(model, ports(model, ['SPS' tag]).RConn(1), ports(model, ['V' tag]).RConn(1));
add_block([M 'Ideal Torque Sensor'], [model '/TS' tag]);
link(model, ports(model, ['V' tag]).LConn(1), ports(model, ['TS' tag]).RConn(1));
link(model, ports(model, ['TS' tag]).LConn(1), port);
link(model, ports(model, ['V' tag]).RConn(2), ref);
out_signal(model, ['T' tag], ports(model, ['TS' tag]).RConn(2));
sense(model, ['W' tag], port, ref);
end

function out_signal(model, tag, ps_port)
add_block('nesl_utility/PS-Simulink Converter', [model '/PSS' tag]);
link(model, ps_port, ports(model, ['PSS' tag]).LConn(1));
add_block('simulink/Sinks/To Workspace', [model '/Y' tag], 'VariableName', tag, 'SaveFormat', 'Timeseries');
add_line(model, ['PSS' tag '/1'], ['Y' tag '/1']);
end

function v = get_out(out, tag, t)
ts = out.get(tag);
v = interp1(ts.Time, squeeze(ts.Data), t);
end

function p = ports(model, name)
p = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end
