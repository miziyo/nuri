function gear_probe(output_folder, name, block_path, params, port_specs, stop_time)
% 051a 시험: 부하 의존 효율과 가변 효율 기어 블록의 손실 식을 확인한다 (051 gear_probe.m에 신호 입력 'S'를 더함).
% port_specs: 행마다 {쪽 ('L'/'R'), 번호, 분야 ('r' 회전 / 't' 직선 / 's' 물리 신호), 원천 ('V' 속도 / 'T' 힘·토크 / 'S' 신호), 시간 식 (u = t)}.
% 물리 신호 포트는 시간 식 → Simulink-PS 변환 → 포트로 잇고, CSV에 (신호 값, 0) 두 열을 쓴다.
% 모든 포트에 원천 → 센서 (토크·힘) → 포트 순서로 잇고, 포트의 속도를 운동 센서로 잰다.
% CSV 열: t, 그다음 포트마다 (속도, 센서 토크·힘). 열 질량이 있으면 끝에 온도 [K].
if nargin < 6
    stop_time = 2;
end
model = 'gear_probe_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/RefR']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/RefT']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'RefR').LConn(1));
add_block(block_path, [model '/G'], params{:});
gp = ports(model, 'G');
tags = cell(1, size(port_specs, 1));
for k = 1:size(port_specs, 1)
    [side, index, domain, source, expr] = port_specs{k, :};
    if side == 'L', port = gp.LConn(index); else, port = gp.RConn(index); end
    tag = sprintf('P%d', k);
    tags{k} = tag;
    attach(model, tag, port, domain, source, expr);
end
set_param(model, 'StopTime', num2str(stop_time), 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'MaxStep', '1e-3', 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all');
set_param([model '/Solver'], 'UseLocalSolver', 'off');
warning_state = warning('off', 'all');
out = sim(model);
warning(warning_state);
t = out.tout;
% 포트 이름 확인: 블록 기록의 마디 이름과 각 마디의 처음 속도를 출력한다.
node_names = {};
children = out.simlog.G.childIds;
for k = 1:numel(children)
    child = out.simlog.G.child(children{k});
    for variable = {'w', 'v'}
        if child.hasChild(variable{1})
            values = child.child(variable{1}).series.values;
            node_names{end + 1} = sprintf('%s.%s(%.6g..%.6g)', children{k}, variable{1}, values(1), values(end)); %#ok<AGROW>
        end
    end
end
fprintf('%s nodes: %s\n', name, strjoin(node_names, ' '));
cols = t;
for k = 1:numel(tags)
    cols = [cols, get_out(out, ['W' tags{k}], t), get_out(out, ['F' tags{k}], t)]; %#ok<AGROW>
end
try
    temp = out.simlog.G.temperature.series;
    cols = [cols, interp1(temp.time, temp.values('K'), t)];
catch
end
writematrix(cols, fullfile(output_folder, ['probe_' name '.csv']));
fprintf('%s done %d rows\n', name, numel(t));
close_system(model, 0);
end

function attach(model, tag, port, domain, source, expr)
if domain == 's'
    add_block('simulink/Sources/Clock', [model '/Clk' tag]);
    add_block('simulink/User-Defined Functions/Fcn', [model '/Fn' tag], 'Expression', expr);
    add_line(model, ['Clk' tag '/1'], ['Fn' tag '/1']);
    add_block('nesl_utility/Simulink-PS Converter', [model '/SPS' tag], 'FilteringAndDerivatives', 'zero');
    add_line(model, ['Fn' tag '/1'], ['SPS' tag '/1']);
    link(model, ports(model, ['SPS' tag]).RConn(1), port);
    add_block('simulink/Sinks/To Workspace', [model '/YW' tag], 'VariableName', ['W' tag], 'SaveFormat', 'Timeseries');
    add_line(model, ['Fn' tag '/1'], ['YW' tag '/1']);
    add_block('simulink/User-Defined Functions/Fcn', [model '/Z' tag], 'Expression', '0*u');
    add_line(model, ['Clk' tag '/1'], ['Z' tag '/1']);
    add_block('simulink/Sinks/To Workspace', [model '/YF' tag], 'VariableName', ['F' tag], 'SaveFormat', 'Timeseries');
    add_line(model, ['Z' tag '/1'], ['YF' tag '/1']);
    return
end
if domain == 'r'
    E = 'fl_lib/Mechanical/Mechanical Sources/';
    vel_src = [E 'Ideal Angular Velocity Source']; frc_src = [E 'Ideal Torque Source'];
    frc_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor';
    mot_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor';
    ref = ports(model, 'RefR').LConn(1); vel_unit = 'rad/s'; frc_unit = 'N*m';
else
    E = 'fl_lib/Mechanical/Mechanical Sources/';
    vel_src = [E 'Ideal Translational Velocity Source']; frc_src = [E 'Ideal Force Source'];
    frc_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Force Sensor';
    mot_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Translational Motion Sensor';
    ref = ports(model, 'RefT').LConn(1); vel_unit = 'm/s'; frc_unit = 'N';
end
add_block('simulink/Sources/Clock', [model '/Clk' tag]);
add_block('simulink/User-Defined Functions/Fcn', [model '/Fn' tag], 'Expression', expr);
add_line(model, ['Clk' tag '/1'], ['Fn' tag '/1']);
unit = vel_unit; src = vel_src;
if source == 'T', unit = frc_unit; src = frc_src; end
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS' tag], 'FilteringAndDerivatives', 'zero', 'Unit', unit);
add_line(model, ['Fn' tag '/1'], ['SPS' tag '/1']);
add_block(src, [model '/Src' tag]);
link(model, ports(model, ['SPS' tag]).RConn(1), ports(model, ['Src' tag]).RConn(1));
add_block(frc_sen, [model '/Sen' tag]);
link(model, ports(model, ['Src' tag]).LConn(1), ports(model, ['Sen' tag]).RConn(1));
link(model, ports(model, ['Sen' tag]).LConn(1), port);
link(model, ports(model, ['Src' tag]).RConn(2), ref);
out_signal(model, ['F' tag], ports(model, ['Sen' tag]).RConn(2));
add_block(mot_sen, [model '/Mot' tag]);
link(model, ports(model, ['Mot' tag]).LConn(1), port);
link(model, ports(model, ['Mot' tag]).RConn(1), ref);
out_signal(model, ['W' tag], ports(model, ['Mot' tag]).RConn(2));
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
