function friction_probe(output_folder, name, block_path, params, slip_expr, normal_value, thermal, stop_time, domain)
% 051c 시험: 마찰 블록의 표 마찰 계수와 열 포트를 검은 상자로 잰다.
% B는 기준에 묶고 F는 속도 원천 (시간 식 slip_expr, u = t)으로 돌린다. 입력 N은 상수 normal_value다.
% thermal이 참이면 열 포트 H를 Perfect Insulator에 잇고 내부 온도를 기록한다.
% CSV 열: t, F 속도, F 센서 토크·힘, (열 모델이면) 온도 [K].
if nargin < 9
    domain = 'r';
end
model = 'friction_probe_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/RefR']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/RefT']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'RefR').LConn(1));
add_block(block_path, [model '/G'], params{:});
gp = ports(model, 'G');
fprintf('%s ports L=%d R=%d\n', name, numel(gp.LConn), numel(gp.RConn));
if domain == 'r'
    ref = ports(model, 'RefR').LConn(1);
    vel_src = 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source';
    frc_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor';
    vel_unit = 'rad/s';
else
    ref = ports(model, 'RefT').LConn(1);
    vel_src = 'fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source';
    frc_sen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Force Sensor';
    vel_unit = 'm/s';
end
% 왼쪽 포트: N (신호), B, (H). 오른쪽 포트: F.
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Nc'], 'constant', num2str(normal_value, 17), 'constant_unit', 'N');
link(model, ports(model, 'Nc').RConn(1), gp.LConn(1));
link(model, gp.LConn(2), ref);
if thermal
    add_block('fl_lib/Thermal/Thermal Elements/Perfect Insulator', [model '/Ins']);
    link(model, ports(model, 'Ins').LConn(1), gp.LConn(3));
end
add_block('simulink/Sources/Clock', [model '/Clk']);
add_block('simulink/User-Defined Functions/Fcn', [model '/Fn'], 'Expression', slip_expr);
add_line(model, 'Clk/1', 'Fn/1');
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', vel_unit);
add_line(model, 'Fn/1', 'SPS/1');
add_block(vel_src, [model '/Src']);
link(model, ports(model, 'SPS').RConn(1), ports(model, 'Src').RConn(1));
add_block(frc_sen, [model '/Sen']);
link(model, ports(model, 'Src').LConn(1), ports(model, 'Sen').RConn(1));
link(model, ports(model, 'Sen').LConn(1), gp.RConn(1));
link(model, ports(model, 'Src').RConn(2), ref);
add_block('nesl_utility/PS-Simulink Converter', [model '/PSS']);
link(model, ports(model, 'Sen').RConn(2), ports(model, 'PSS').LConn(1));
add_block('simulink/Sinks/To Workspace', [model '/Y'], 'VariableName', 'FT', 'SaveFormat', 'Timeseries');
add_line(model, 'PSS/1', 'Y/1');
set_param(model, 'StopTime', num2str(stop_time), 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'MaxStep', num2str(stop_time / 4000), 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all');
set_param([model '/Solver'], 'UseLocalSolver', 'off');
warning_state = warning('off', 'all');
out = sim(model);
warning(warning_state);
t = out.tout;
ts = out.get('FT');
torque = interp1(ts.Time, squeeze(ts.Data), t);
speed = zeros(size(t));
for i = 1:numel(t)
    speed(i) = eval_expr(slip_expr, t(i));
end
cols = [t, speed, torque];
if thermal
    temp = find_temperature(out.simlog.G);
    cols = [cols, interp1(temp.time, temp.values('K'), t)];
end
writematrix(cols, fullfile(output_folder, ['probe_' name '.csv']));
fprintf('%s done %d rows\n', name, numel(t));
close_system(model, 0);
end

function value = eval_expr(expr, u) %#ok<INUSD>
value = eval(expr);
end

function series = find_temperature(node)
% 블록 기록에서 첫 번째 temperature 변수를 찾는다 (기본 클러치 안쪽에 있다).
series = [];
if node.hasChild('temperature')
    series = node.child('temperature').series;
    return
end
ids = node.childIds;
for k = 1:numel(ids)
    series = find_temperature(node.child(ids{k}));
    if ~isempty(series)
        return
    end
end
end

function p = ports(model, name)
p = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end
