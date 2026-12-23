function data = simscape_block_probe(spec)
% spec.inputs를 앞에서부터 풀고, 풀이가 멈추면 멈춘 행부터 새로 시작한다. 새로 시작해도 바로 멈추는 행은 뺀다 (data.skipped에 행 번호).
first = 1;
count = size(spec.inputs, 1);
data = struct('names', {{}}, 'values', [], 'skipped', []);
while first <= count
    part = spec;
    part.inputs = spec.inputs(first:end, :);
    [piece, solved] = probe_run(part);
    if solved > 0
        piece.values(:, 1) = piece.values(:, 1) + first - 1;
        data.names = piece.names;
        data.values = [data.values; piece.values];
        first = first + solved;
    else
        data.skipped(end + 1) = first;
        first = first + 1;
    end
end
end

function [data, solved] = probe_run(spec)
% 블록 하나를 강제 입력으로 풀고 simlog 변수를 읽는 블랙박스 탐침 도구다 (작업 503f, 503g).
% spec.block     라이브러리 경로, spec.params 매개변수 이름과 값 목록, spec.fluid 등온 액체 물성 매개변수 목록 (없으면 기본값).
% spec.ports     {포트 선택, 종류, 입력 열 번호 (또는 [])}의 목록. 포트 선택은 'L1' = LConn(1), 'R2' = RConn(2)다.
%   종류: 'IL' (압력 [Pa] 강제 저장조), 'TL' (압력 [Pa]·온도 [K] 강제 저장조, 입력 열 두 개), 'signal' (물리 신호 입력, 단위는 네 번째 항목),
%         'omega' (각속도 [rad/s] 강제), 'velocity' (속도 [m/s] 강제), 'force' (힘 [N] 강제), 'ground_r', 'ground_t' (바닥).
% spec.inputs    행 = 1 s 간격의 강제 값 (앞 0.3 s는 앞 값에서 직선으로 바뀐다), 열 = 입력. spec.read_offsets 계단 안에서 읽는 시각 [s] (기본 0.5).
% data.names, data.values: 시각, 입력, 블록 simlog의 스칼라 변수 전부. 압력은 Pa, 일률은 W, 나머지는 기록 단위다.
model = 'simscape_block_probe_model';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
block = [model '/block'];
add_block(spec.block, block);
for k = 1:2:numel(spec.params)
    set_param(block, spec.params{k}, spec.params{k + 1});
end
ports = get_param(block, 'PortHandles');
solver_handle = [];
ground_handles = struct('r', [], 't', []);
fluid_done = false;
for k = 1:numel(spec.ports)
    item = spec.ports{k};
    handle = pick_port(ports, item{1});
    tag = sprintf('p%d', k);
    switch item{2}
        case 'IL'
            source = [model '/' tag];
            add_block('fl_lib/Isothermal Liquid/Elements/Reservoir (IL)', source, 'pressure_input', 'true');
            other = get_param(source, 'PortHandles');
            all_handles = [other.LConn other.RConn];
            connect_signal(model, tag, 'Pa', spec.inputs(:, item{3}), all_handles, handle);
            if ~fluid_done
                add_block('fl_lib/Isothermal Liquid/Utilities/Isothermal Liquid Properties (IL)', [model '/fluid'], spec.fluid{:});
                fluid = get_param([model '/fluid'], 'PortHandles');
                add_line(model, fluid.RConn(1), handle);
                fluid_done = true;
            end
            solver_handle = handle;
        case 'TL'
            source = [model '/' tag];
            add_block('fl_lib/Thermal Liquid/Elements/Reservoir (TL)', source, 'pressure_input', 'true', 'temperature_input', 'true');
            other = get_param(source, 'PortHandles');
            % 저장조의 첫 신호 포트가 온도, 다음이 압력이다.
            free = connect_signal(model, [tag 'T'], 'K', spec.inputs(:, item{3}(2)), [other.LConn other.RConn], []);
            connect_signal(model, [tag 'p'], 'Pa', spec.inputs(:, item{3}(1)), free, handle);
            solver_handle = handle;
        case 'signal'
            converter = add_steps(model, tag, item{4}, spec.inputs(:, item{3}));
            add_line(model, converter, handle);
        case {'omega', 'velocity', 'force'}
            library = 'fl_lib/Mechanical/Mechanical Sources/';
            list = struct('omega', 'Ideal Angular Velocity Source', 'velocity', 'Ideal Translational Velocity Source', ...
                'force', 'Ideal Force Source');
            units = struct('omega', 'rad/s', 'velocity', 'm/s', 'force', 'N');
            source = [model '/' tag];
            add_block([library list.(item{2})], source);
            other = get_param(source, 'PortHandles');   % LConn [구동 쪽], RConn [신호, 기준].
            converter = add_steps(model, tag, units.(item{2}), spec.inputs(:, item{3}));
            add_line(model, converter, other.RConn(1));
            add_line(model, other.LConn(1), handle);
            if strcmp(item{2}, 'omega')
                ground_handles.r = to_ground(model, ground_handles.r, other.RConn(2), 'r');
            else
                ground_handles.t = to_ground(model, ground_handles.t, other.RConn(2), 't');
            end
            if isempty(solver_handle)
                solver_handle = handle;
            end
        case 'ground_r'
            ground_handles.r = to_ground(model, ground_handles.r, handle, 'r');
        case 'ground_t'
            ground_handles.t = to_ground(model, ground_handles.t, handle, 't');
        otherwise
            error('모르는 포트 종류: %s', item{2});
    end
end
add_block('nesl_utility/Solver Configuration', [model '/solver']);
solver = get_param([model '/solver'], 'PortHandles');
add_line(model, solver.RConn(1), solver_handle);
if ~isfield(spec, 'read_offsets')
    spec.read_offsets = 0.5;
end
count = size(spec.inputs, 1);
[offset_grid, step_grid] = ndgrid(spec.read_offsets(:), 0:count - 1);
read_times = step_grid(:) + offset_grid(:);
set_param(model, 'StopTime', num2str(count), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.25', ...
    'MaxConsecutiveMinStep', '20', 'MinStepSizeMsg', 'error', ...
    'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', mat2str(read_times', 17), ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
previous = warning('off', 'all');
restore = onCleanup(@() warning(previous));
out = sim(model, 'TimeOut', 60, 'CaptureErrors', 'on');
data = struct('names', {{}}, 'values', []);
solved = 0;
if isempty(out.tout)
    if ~contains(out.ErrorMessage, '초기') && ~contains(lower(out.ErrorMessage), 'initial')
        error('%s', out.ErrorMessage);
    end
    return
end
% 마지막으로 다 푼 행까지만 쓴다.
if out.tout(end) < count
    solved = floor(out.tout(end) - max(spec.read_offsets) + 1);
else
    solved = count;
end
if solved < 1
    solved = 0;
    return
end
read_times = read_times(step_grid(:) < solved);
step_grid = step_grid(:, 1:solved);
input_names = arrayfun(@(k) sprintf('input%d', k), 1:size(spec.inputs, 2), 'UniformOutput', false);
data.names = [{'t_s'}, input_names];
data.values = [read_times, spec.inputs(step_grid(:) + 1, :)];
data = read_node(data, '', out.simlog.block, read_times);
end

function data = read_node(data, prefix, node, read_times)
% simlog 마디를 아래까지 따라가며 스칼라 시계열을 읽는다.
children = node.childIds;
if isempty(children)
    series = node.series;
    unit = char(series.unit);
    if any(strcmp(unit, {'MPa', 'bar'}))
        unit = 'Pa';
    elseif strcmp(unit, 'kW')
        unit = 'W';
    end
    samples = series.values(unit);
    if size(samples, 2) ~= 1 || size(samples, 1) < 2
        return
    end
    times = series.time;
    picked = zeros(numel(read_times), 1);
    for k = 1:numel(read_times)
        [~, index] = min(abs(times - read_times(k)));
        picked(k) = samples(index);
    end
    data.names{end + 1} = [prefix '_[' unit ']'];
    data.values(:, end + 1) = picked;
    return
end
for k = 1:numel(children)
    if isempty(prefix)
        name = children{k};
    else
        name = [prefix '_' children{k}];
    end
    data = read_node(data, name, node.child(children{k}), read_times);
end
end

function free = connect_signal(model, tag, unit, points, handles, target)
% 저장조의 신호 포트와 보존 포트를 이어 보고 가른다. target이 있으면 남은 첫 보존 포트를 잇는다.
converter = add_steps(model, tag, unit, points);
free = handles;
for k = 1:numel(handles)
    try
        add_line(model, converter, handles(k));
        free(k) = [];
        break
    catch
    end
end
if ~isempty(target)
    for k = 1:numel(free)
        try
            add_line(model, free(k), target);
            free(k) = [];
            break
        catch
        end
    end
end
end

function ground = to_ground(model, ground, handle, kind)
if isempty(ground)
    if kind == 'r'
        path = 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference';
    else
        path = 'fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference';
    end
    add_block(path, [model '/ground_' kind]);
    reference = get_param([model '/ground_' kind], 'PortHandles');
    ground = [reference.LConn reference.RConn];
    ground = ground(1);
end
add_line(model, ground, handle);
end

function handle = pick_port(ports, selector)
index = str2double(selector(2:end));
if selector(1) == 'L'
    handle = ports.LConn(index);
else
    handle = ports.RConn(index);
end
end

function output = add_steps(model, tag, unit, points)
% 1 s마다 새 값으로 간다. 앞의 0.3 s는 직선으로 잇는다 (계단이면 대수 방정식이 풀리지 않는 점이 있다).
count = numel(points);
starts = (1:count - 1)';
times = [0; reshape([starts, starts + 0.3]', [], 1); count];
values = [points(1); reshape([points(1:end - 1), points(2:end)]', [], 1); points(end)];
samples = [times, values];
add_block('simulink/Sources/From Workspace', [model '/' tag '_u'], 'VariableName', mat2str(samples, 17), 'SampleTime', '0', ...
    'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/' tag '_s'], 'Unit', unit);
source = get_param([model '/' tag '_u'], 'PortHandles');
converter = get_param([model '/' tag '_s'], 'PortHandles');
add_line(model, source.Outport(1), converter.Inport(1));
output = converter.RConn(1);
end
