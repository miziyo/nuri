function model = simscape_hydraulic(output_folder, name, variant, selection)
% 작업 058d, 058f: 유압 시험 모델 H1~H5를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_hydraulic()                    -> benchmarks/data/simscape_hydraulic_H1.csv ~ H5.csv
%       simscape_hydraulic(output_folder)       -> 그 폴더에 같은 이름으로
%       simscape_hydraulic(output_folder, [], [], {'H4', 'H5'}) -> 고른 모델만
%       model = simscape_hydraulic([], name, variant) -> 모델만 만든다.
%         variant 'reversed'는 블록을 거꾸로 추가한다 (시작값이 순서와 무관한지 확인용).
% 모델 정의는 hydraulic_models.m에 있다. 블록의 handles와 input_handle을 주면 그 핸들 번호를 쓴다. 입력은 PS Sine Wave다.
% 포트 (R2026a): 포트 핸들 [LConn RConn]에서 보존 포트가 먼저 온다. 두 포트 블록은 A = LConn(1), B = RConn(1),
%   한 포트 블록은 남은 첫 핸들이다. 나머지 핸들이 신호 포트이고 입력이 있으면 그 첫째가 입력, 다음이 출력이다.
%   순서가 틀리면 물리 포트와 신호 포트가 섞여 모델이 컴파일되지 않는다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s.

names = {'H1', 'H2', 'H3', 'H4', 'H5'};
if nargin >= 4 && ~isempty(selection)
    names = selection;
end
if nargin < 3 || isempty(variant)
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
    spec = hydraulic_models(names{k});
    model = build_model(names{k}, 'normal');
    out = sim(model, 'TimeOut', 120);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_hydraulic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name, variant)
spec = hydraulic_models(name);
model = ['hydraulic_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
for k = 1:size(spec.inputs, 1)
    source = sprintf('%s/u%d', model, k);
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', source, ...
        'amplitude', num2str(spec.inputs(k, 1), 17), 'bias', num2str(spec.inputs(k, 2), 17), ...
        'frequency_SI', num2str(spec.inputs(k, 3), 17), 'frequency_SI_unit', 'Hz', 'phase', num2str(spec.inputs(k, 4), 17));
end
order = 1:numel(spec.blocks);
if strcmp(variant, 'reversed')
    order = fliplr(order);
end
for k = order
    item = spec.blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(['fl_lib/' item.lib], block, item.params{:});
    ports = get_param(block, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    if ~isempty(item.handles)
        conserving = handles(item.handles);
    elseif numel(item.ports) == 2
        conserving = [ports.LConn(1) ports.RConn(1)];
    else
        conserving = handles(1);
    end
    signals = setdiff(handles, conserving, 'stable');
    if item.input_handle > 0
        signals = [handles(item.input_handle), setdiff(signals, handles(item.input_handle), 'stable')];
    end
    for j = 1:numel(item.ports)
        nodes = connect_node(model, nodes, item.ports{j}, conserving(j));
    end
    if item.input > 0
        source = get_param(sprintf('%s/u%d', model, item.input), 'PortHandles');
        add_line(model, source.RConn(1), signals(1), 'autorouting', 'on');
        signals = signals(2:end);
    end
    for j = 1:numel(item.outputs)
        add_output(model, signals(j), item.outputs(j));
    end
end
first = spec.blocks{1}.ports{1};
add_line(model, solver.RConn(1), nodes(first), 'autorouting', 'on');
times = sprintf('linspace(0, %.17g, %d)', spec.t_end, spec.n_out);
set_param(model, 'StopTime', num2str(spec.t_end, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', times, ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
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
