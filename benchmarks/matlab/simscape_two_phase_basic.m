function model = simscape_two_phase_basic(output_folder, names, variant)
% 작업 059g1: 2상 유체 기본 망 시험 모델을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_two_phase_basic()                      -> benchmarks/data/simscape_two_phase_basic_<이름>.csv
%       simscape_two_phase_basic(output_folder, names)  -> 그 폴더에, names (셀 배열)만
%       model = simscape_two_phase_basic([], name, variant) -> 모델만 만든다 (variant 'reversed'는 블록을 거꾸로 추가).
% 모델 정의는 two_phase_basic_models.m에 있다. 보존 포트와 신호 포트는 항목의 핸들 이름 (L1 = LConn(1))으로 잇는다.
% 출력은 SI 단위로 바꾼다 (PS-Simulink Converter의 Unit). 벡터 출력은 없다.
% 모델의 input_units (선택)는 입력 신호 원천의 단위다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol은 모델의 abs_tol, MaxStep 0.01 s.

if nargin < 3
    variant = 'normal';
end
if nargin >= 2 && ischar(names)
    model = build_model(names, variant);
    return
end
if nargin < 2 || isempty(names)
    names = {'P1', 'P2', 'P3', 'TP1', 'TP2', 'TP3', 'TP4', 'TP5', 'TP6', 'TP7'};
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    spec = two_phase_basic_models(names{k});
    model = build_model(names{k}, 'normal');
    timeout = 120;
    if isfield(spec, 'timeout')
        timeout = spec.timeout;
    end
    out = sim(model, 'TimeOut', timeout);
    if out.tout(end) < spec.t_end
        error('%s stopped at t = %g s (time out)', names{k}, out.tout(end));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_two_phase_basic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, expanded_names(spec)], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name, variant)
spec = two_phase_basic_models(name);
model = ['two_phase_basic_' name];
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
    % 단위 없는 신호는 받는 입력의 기본 단위로 읽힌다 (압력 원천 (2P)은 MPa). 단위가 정해진 입력은 진폭과 편차에 단위를 붙인다.
    if isfield(spec, 'input_units') && ~isempty(spec.input_units{k})
        set_param(source, 'amplitude_unit', spec.input_units{k}, 'bias_unit', spec.input_units{k});
    end
end
% 출력 포트를 번호 순서로 먼저 만든다 (블록 순서를 바꿔도 출력 번호가 같다).
for k = 1:numel(spec.output_names)
    add_block('simulink/Sinks/Out1', sprintf('%s/y%d', model, k), 'Port', num2str(k));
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
    for j = 1:numel(item.ports)
        nodes = connect_node(model, nodes, item.ports{j}, handle_of(ports, item.handles{j}));
    end
    for j = 1:numel(item.input)
        if item.input(j) > 0
            source = get_param(sprintf('%s/u%d', model, item.input(j)), 'PortHandles');
            add_line(model, source.RConn(1), handle_of(ports, item.input_handle{j}), 'autorouting', 'on');
        end
    end
    for j = 1:numel(item.outputs)
        index = item.outputs(j);
        add_output(model, handle_of(ports, item.output_handles{j}), index, spec.output_units{index}, ...
            isfield(spec.output_widths, spec.output_names{index}));
    end
end
first = spec.blocks{1}.ports{1};
add_line(model, solver.RConn(1), nodes(first), 'autorouting', 'on');
times = sprintf('linspace(0, %.17g, %d)', spec.t_end, spec.n_out);
set_param(model, 'StopTime', num2str(spec.t_end, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', spec.abs_tol, 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', times, ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function handle = handle_of(ports, label)
index = str2double(label(2:end));
if label(1) == 'L'
    handle = ports.LConn(index);
else
    handle = ports.RConn(index);
end
end

function nodes = connect_node(model, nodes, key, handle)
if isKey(nodes, key)
    add_line(model, nodes(key), handle, 'autorouting', 'on');
else
    nodes(key) = handle;
end
end

function add_output(model, handle, index, unit, vector)
% vector가 참이면 열 벡터 신호를 1차원 배열로 바꾸어 출력한다 (Array 저장 형식의 조건).
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', unit);
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
if vector
    reshape = sprintf('%s/y%d_flat', model, index);
    add_block('simulink/Math Operations/Reshape', reshape, 'OutputDimensionality', '1-D array');
    r = get_param(reshape, 'PortHandles');
    add_line(model, c.Outport(1), r.Inport(1), 'autorouting', 'on');
    add_line(model, r.Outport(1), o.Inport(1), 'autorouting', 'on');
else
    add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
end

function names = expanded_names(spec)
% 벡터 출력 (output_widths에 폭이 있는 이름)을 이름1, 이름2, ...로 펼친다.
names = {};
for k = 1:numel(spec.output_names)
    name = spec.output_names{k};
    if isfield(spec.output_widths, name)
        for j = 1:spec.output_widths.(name)
            names{end + 1} = sprintf('%s%d', name, j); %#ok<AGROW>
        end
    else
        names{end + 1} = name; %#ok<AGROW>
    end
end
end
