function model = simscape_ab_pb_actuator(output_folder, name, variant)
% 작업 057d: Relative Angle Actuator (AB), Length Actuator (PB) 시험 모델 R1, R2, L1, L2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_ab_pb_actuator()                    -> benchmarks/data/simscape_ab_pb_actuator_R1.csv ... L2.csv
%       simscape_ab_pb_actuator(output_folder)       -> 그 폴더에 같은 이름으로
%       model = simscape_ab_pb_actuator([], name, variant) -> 모델만 만든다.
%         variant 'reversed'는 블록을 거꾸로 추가한다 (시작값이 순서와 무관한지 확인용).
% 모델 정의는 ab_pb_actuator_models.m에 있다.
% 입력: Simulink Sine Wave -> Simulink-PS Converter (Filter input, derivatives calculated, second-order, 시정수 tau).
% 포트 (R2026a, 위치로 확인): 왼쪽 = B, 오른쪽 첫 포트 = F (또는 R), 위쪽 = 입력 S, 아래쪽 = 센서 출력.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s.

names = {'R1', 'R2', 'L1', 'L2'};
if nargin < 3
    variant = 'normal';
end
if nargin >= 2 && ~isempty(name)
    model = build_model(name, variant);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    spec = ab_pb_actuator_models(names{k});
    model = build_model(names{k}, 'normal');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_ab_pb_actuator_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name, variant)
spec = ab_pb_actuator_models(name);
model = ['ab_pb_actuator_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
if strcmp(spec.world, 'AB')
    add_block('fl_lib/Rotational/Elements/Rotational World (AB)', [model '/World']);
else
    add_block('fl_lib/Translational/Elements/Translational World (PB)', [model '/World']);
end
world = get_param([model '/World'], 'PortHandles');
nodes('0') = world.RConn(1);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), world.RConn(1), 'autorouting', 'on');
converter_library = sprintf('nesl_utility/Simulink-PS%sConverter', newline);
for k = 1:size(spec.inputs, 1)
    sine = sprintf('%s/sine%d', model, k);
    source = sprintf('%s/u%d', model, k);
    add_block('simulink/Sources/Sine Wave', sine, 'SineType', 'Time based', ...
        'Amplitude', num2str(spec.inputs(k, 1), 17), 'Bias', num2str(spec.inputs(k, 2), 17), ...
        'Frequency', num2str(2 * pi * spec.inputs(k, 3), 17), 'Phase', num2str(spec.inputs(k, 4), 17));
    add_block(converter_library, source, 'Unit', spec.unit, 'FilteringAndDerivatives', 'filter', ...
        'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', num2str(spec.tau, 17));
    sine_ports = get_param(sine, 'PortHandles');
    source_ports = get_param(source, 'PortHandles');
    add_line(model, sine_ports.Outport(1), source_ports.Inport(1), 'autorouting', 'on');
end
order = 1:numel(spec.blocks);
if strcmp(variant, 'reversed')
    order = fliplr(order);
end
for k = order
    item = spec.blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(['fl_lib/' item.lib], block, item.params{:});
    sides = port_sides(block);
    if ~isempty(item.left)
        nodes = connect_node(model, nodes, node_key(item.left), sides.left(1));
    end
    if ~isempty(item.right)
        nodes = connect_node(model, nodes, node_key(item.right), sides.right(1));
    end
    if item.input > 0
        source = get_param(sprintf('%s/u%d', model, item.input), 'PortHandles');
        add_line(model, source.RConn(1), sides.top(1), 'autorouting', 'on');
    end
    for j = 1:numel(item.outputs)
        add_output(model, sides.bottom(j), item.outputs(j));
    end
end
times = sprintf('linspace(0, %.17g, %d)', spec.t_end, spec.n_out);
set_param(model, 'StopTime', num2str(spec.t_end, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', times, ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function key = node_key(node)
if ischar(node)
    key = node;
else
    key = num2str(node);
end
end

function nodes = connect_node(model, nodes, key, handle)
if isKey(nodes, key)
    add_line(model, nodes(key), handle, 'autorouting', 'on');
else
    nodes(key) = handle;
end
end

function add_output(model, handle, index)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end

function sides = port_sides(block)
% 물리 포트를 블록 테두리 위치로 나누고 변을 따라 정렬한다.
ports = get_param(block, 'PortHandles');
handles = [ports.LConn ports.RConn];
position = get_param(block, 'Position');
names = {'left', 'right', 'top', 'bottom'};
sides = struct('left', [], 'right', [], 'top', [], 'bottom', []);
keys = struct('left', [], 'right', [], 'top', [], 'bottom', []);
for h = handles
    p = get_param(h, 'Position');
    distance = [abs(p(1) - position(1)), abs(p(1) - position(3)), abs(p(2) - position(2)), abs(p(2) - position(4))];
    [~, side_index] = min(distance);
    side = names{side_index};
    sides.(side)(end + 1) = h;
    if side_index <= 2
        keys.(side)(end + 1) = p(2);
    else
        keys.(side)(end + 1) = p(1);
    end
end
for k = 1:numel(names)
    [~, sorted] = sort(keys.(names{k}));
    sides.(names{k}) = sides.(names{k})(sorted);
end
end
