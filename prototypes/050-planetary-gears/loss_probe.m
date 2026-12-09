function loss_probe(output_folder, only)
% 050 시험: 암호화된 Sun-Planet, Ring-Planet과 공개된 Planet-Planet의 손실 식을 확인한다.
% 두 포트 (a, b)는 속도 원천 ω_a = A sin(2π t) + c_a, ω_b = c_b로 정하고, 세 번째 포트에 일정 토크를 건다.
% a, b 포트의 토크를 이상 토크 센서로 기록한다. 열: t, ω_a, ω_b, ω_3, τ_a, τ_b.
% 열 이름: 이름, 블록, a 포트, b 포트, 세 번째 포트, 진폭, c_a, c_b, 토크, 매개변수.
lib = 'sdl_lib';
load_system(lib);
names = find_system(lib, 'LookUnderMasks', 'all', 'RegExp', 'on', 'Name', '^(Sun-Planet|Ring-Planet|Planet-Planet)$');
block_of = containers.Map();
for k = 1:numel(names)
    block_of(get_param(names{k}, 'Name')) = names{k};
end
fm = enumeration('sdl.enum.gear_friction');
const_eff = ['sdl.enum.gear_friction.' char(fm(2))];
temp_eff = ['sdl.enum.gear_friction.' char(fm(3))];
thermal = {'friction_model', temp_eff, 'temperature_TLU', '[280 300 320]', 'efficiency_TLU', '[0.95 0.9 0.85]', 'thermal_mass', '5', 'pwr_thr', '0.5', 'temperature', '300'};
tests = {
    % 이름, 블록, a, b, 세 번째, A, c_a, c_b, 토크, 매개변수
    'SP0', 'Sun-Planet', 'S', 'C', 'P', 2, 0, 0.3, 1, {'ratio', '2'}
    'SP1', 'Sun-Planet', 'S', 'C', 'P', 2, 0, 0.3, 1, {'ratio', '2', 'friction_model', const_eff, 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0.1'}
    'SP2', 'Sun-Planet', 'P', 'C', 'S', 2, 0, 0.3, 1, {'ratio', '2', 'friction_model', const_eff, 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0'}
    'RP1', 'Ring-Planet', 'R', 'C', 'P', 2, 0, 0.3, 1, {'ratio', '3', 'friction_model', const_eff, 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0.1'}
    'RP2', 'Ring-Planet', 'P', 'C', 'R', 2, 0, 0.3, 1, {'ratio', '3', 'friction_model', const_eff, 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0'}
    'TD0', 'Sun-Planet', 'S', 'C', 'P', 20, 0, 0.3, 5, [{'ratio', '2', 'mu_visc', '0'}, thermal]
    'TD1', 'Sun-Planet', 'S', 'C', 'P', 20, 0, 0.3, 5, [{'ratio', '2', 'mu_visc', '0.1'}, thermal]
    'PP1', 'Planet-Planet', 'Pi', 'C', 'Po', 2, 0, 0.3, 1, {'ratio', '2', 'friction_model', const_eff, 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0.1'}
    };
for k = 1:size(tests, 1)
    [name, blk, pa, pb, p3, amp, ca, cb, tau, params] = tests{k, :};
    if nargin > 1 && ~any(strcmp(only, name)), continue; end
    model = 'loss_probe_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility');
    R = 'fl_lib/Mechanical/Rotational Elements/';
    S = 'fl_lib/Mechanical/Mechanical Sources/';
    M = 'fl_lib/Mechanical/Mechanical Sensors/';
    add_block('nesl_utility/Solver Configuration', [model '/Solver']);
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
    ref = ports(model, 'Ref').LConn(1);
    link(model, ports(model, 'Solver').RConn(1), ref);
    add_block(block_of(blk), [model '/G'], params{:});
    gp = gear_ports(model, blk);
    % a 포트: 사인 속도 + c_a, b 포트: 일정 속도 c_b. 원천과 기어 사이에 토크 센서를 둔다.
    drive(model, 'A', gp.(pa), sprintf('%.17g*sin(2*pi*u)+%.17g', amp, ca), ref, M, S);
    drive(model, 'B', gp.(pb), sprintf('%.17g+0*u', cb), ref, M, S);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Tau'], 'constant', num2str(tau, 17), 'constant_unit', 'N*m');
    add_block([S 'Ideal Torque Source'], [model '/TSrc3']);
    link(model, ports(model, 'Tau').RConn(1), ports(model, 'TSrc3').RConn(1));
    link(model, ports(model, 'TSrc3').LConn(1), gp.(p3));
    link(model, ports(model, 'TSrc3').RConn(2), ref);
    add_block([M 'Ideal Rotational Motion Sensor'], [model '/MS3']);
    link(model, ports(model, 'MS3').LConn(1), gp.(p3));
    link(model, ports(model, 'MS3').RConn(1), ref);
    out_signal(model, 'W3', ports(model, 'MS3').RConn(2));
    set_param(model, 'StopTime', '2', 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'MaxStep', '1e-3', 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all');
    set_param([model '/Solver'], 'UseLocalSolver', 'off');
    out = sim(model);
    t = out.tout;
    cols = [t, get_out(out, 'WA', t), get_out(out, 'WB', t), get_out(out, 'W3', t), get_out(out, 'TA', t), get_out(out, 'TB', t)];
    if any(strcmp(params, 'temperature_TLU'))
        temp = out.simlog.G.temperature.series;
        cols = [cols, interp1(temp.time, temp.values('K'), t)];
    end
    writematrix(cols, fullfile(output_folder, ['loss_' name '.csv']));
    fprintf('%s done %d rows\n', name, numel(t));
    close_system(model, 0);
end
end

function gp = gear_ports(model, blk)
p = ports(model, 'G');
names = get_param([model '/G'], 'PortHandles');
% 포트 이름은 블록 아이콘 순서다: 왼쪽 LConn, 오른쪽 RConn.
switch blk
    case 'Sun-Planet', gp = struct('C', p.LConn(1), 'P', p.RConn(1), 'S', p.RConn(2));
    case 'Ring-Planet', gp = struct('C', p.LConn(1), 'P', p.LConn(2), 'R', p.RConn(1));
    case 'Planet-Planet', gp = struct('C', p.LConn(1), 'Po', p.RConn(1), 'Pi', p.RConn(2));
end
end

function drive(model, tag, port, expr, ref, M, S)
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
add_block([M 'Ideal Rotational Motion Sensor'], [model '/MS' tag]);
link(model, ports(model, ['MS' tag]).LConn(1), port);
link(model, ports(model, ['MS' tag]).RConn(1), ref);
out_signal(model, ['W' tag], ports(model, ['MS' tag]).RConn(2));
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
