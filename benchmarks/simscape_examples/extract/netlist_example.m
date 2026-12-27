function [kinds_text, count, warnings] = netlist_example(model, out)
% 열려 있는 (update가 된) 모델의 넷리스트를 <out>/<model>.netlist.txt에 쓴다.
% 다른 점: 활성 변형만 따라간다. 예제 자체 라이브러리의 하위 시스템은 안까지 편다. MathWorks 라이브러리 블록은 잎으로 둔다.
% Connection Label과 Simscape Bus의 마디를 합친다. 큰 배열과 From Workspace/File 자료는 data 폴더에 csv로 쓴다.
warnings = '';
fid = fopen(fullfile(out, [model '.netlist.txt']), 'w', 'n', 'UTF-8');
cleanup = onCleanup(@() fclose(fid));
data_folder = fullfile(out, 'data');
fprintf(fid, '# %s\n', model);
for name = {'Solver', 'SolverType', 'StartTime', 'StopTime', 'RelTol', 'AbsTol', 'MaxStep', 'FixedStep', 'ZeroCrossControl', 'SimscapeNormalizeSystem'}
    try, fprintf(fid, '%s: %s\n', name{1}, char(string(get_param(model, name{1})))); catch, end
end
for name = {'PreLoadFcn', 'PostLoadFcn', 'InitFcn', 'StartFcn'}
    text = get_param(model, name{1});
    if ~isempty(strtrim(text)), fprintf(fid, '%s:\n%s\n', name{1}, indent(text)); end
end

leaves = {};       % 넷리스트에 쓰는 블록
subsystems = {};   % 펴는 하위 시스템
collect(model);

parent = containers.Map('KeyType', 'double', 'ValueType', 'double');
everything = [leaves, subsystems];
for b = 1:numel(everything)
    handles = get_param(everything{b}, 'PortHandles');
    connectivity = get_param(everything{b}, 'PortConnectivity');
    for c = 1:numel(connectivity)
        tokens = regexp(connectivity(c).Type, '^(LConn|RConn)(\d+)$', 'tokens');
        if isempty(tokens), continue, end
        own = handles.(tokens{1}{1})(str2double(tokens{1}{2}));
        add_node(own);
        for other = reshape(connectivity(c).DstPort, 1, [])
            if other > 0 && ishandle(other), add_node(other); unite(own, other); end
        end
    end
end
for s = 1:numel(subsystems)
    join_subsystem(subsystems{s});
end
join_labels();
for pass = 1:5, join_buses(pass == 1); end

roots = containers.Map('KeyType', 'double', 'ValueType', 'double');
kinds = {};
fprintf(fid, '\n## 블록\n');
for b = 1:numel(leaves)
    write_block(leaves{b});
end
for s = 1:numel(subsystems)
    if strcmp(get_param(subsystems{s}, 'Mask'), 'on')
        fprintf(fid, '### %s\ntype: 편 하위 시스템 (마스크)\n', clean(subsystems{s}));
        reference = get_param(subsystems{s}, 'ReferenceBlock');
        if ~isempty(reference), fprintf(fid, 'library: %s\n', clean(reference)); end
        try, write_parameters(subsystems{s}, reshape(get_param(subsystems{s}, 'MaskNames'), 1, [])); catch, end
        handles = get_param(subsystems{s}, 'PortHandles');
        write_ports('L', handles.LConn);
        write_ports('R', handles.RConn);
    end
end

fprintf(fid, '\n## 신호 (출발 -> 도착, 하위 시스템 경계의 포트 번호 포함)\n');
lines = find_system(model, 'FindAll', 'on', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.activeVariants, 'Type', 'line');
known = containers.Map(everything, num2cell(true(1, numel(everything))));
written = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 1:numel(lines)
    source = get_param(lines(k), 'SrcPortHandle');
    if source <= 0 || any(strcmp(get_param(source, 'PortType'), {'connection', 'lconn', 'rconn'})), continue, end
    from = get_param(source, 'Parent');
    if ~isKey(known, from), continue, end
    for d = reshape(get_param(lines(k), 'DstPortHandle'), 1, [])
        if d <= 0, continue, end
        type = get_param(d, 'PortType');
        suffix_text = '';
        if ~strcmp(type, 'inport'), suffix_text = [' (' type ')']; end
        text = sprintf('%s:%d -> %s:%d%s', clean(from), get_param(source, 'PortNumber'), clean(get_param(d, 'Parent')), get_param(d, 'PortNumber'), suffix_text);
        if ~isKey(written, text)
            written(text) = true;
            fprintf(fid, '%s\n', text);
        end
    end
end

try
    write_stateflow();
catch e
    warnings = [warnings 'Stateflow: ' clean(e.message) '; '];
end
write_workspace('모델 작업 공간 변수', get_param(model, 'ModelWorkspace'));
write_base();

[unique_kinds, ~, index] = unique(kinds);
if isempty(kinds), amounts = []; else, amounts = accumarray(index(:), 1); end
parts = cell(1, numel(unique_kinds));
for i = 1:numel(unique_kinds), parts{i} = sprintf('%dx %s', amounts(i), unique_kinds{i}); end
kinds_text = strjoin(parts, '; ');
count = numel(kinds);

    function collect(system)
        children = find_system(system, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.allVariants, 'Type', 'block');
        children = setdiff(children, {system}, 'stable');
        active = '';
        if ~strcmp(system, model) && strcmp(get_param(system, 'Variant'), 'on')
            try, active = get_param(system, 'CompiledActiveChoiceBlock'); catch, end
            if isempty(active)
                try, active = get_param(system, 'ActiveVariantBlock'); catch, end
            end
            fprintf(fid, '변형 하위 시스템 %s: 활성 = %s\n', clean(system), clean(active));
        end
        for i = 1:numel(children)
            block = children{i};
            type = get_param(block, 'BlockType');
            if strcmp(get_param(block, 'Commented'), 'on')
                fprintf(fid, '주석 처리된 블록 (무시): %s\n', clean(block));
                continue
            end
            if ~isempty(active) && strcmp(type, 'SubSystem') && ~strcmp(block, active), continue, end
            if strcmp(type, 'SubSystem') && ~is_leaf(block)
                subsystems{end + 1} = block; %#ok<AGROW>
                collect(block);
            else
                leaves{end + 1} = block; %#ok<AGROW>
            end
        end
    end

    function tf = is_leaf(block)
        tf = false;
        try
            if ~strcmp(get_param(block, 'SFBlockType'), 'NONE'), tf = true; return, end
        catch
        end
        reference = get_param(block, 'ReferenceBlock');
        if isempty(reference), return, end
        library = extractBefore([reference '/'], '/');
        try
            if ~bdIsLoaded(library), load_system(library); end
            file = get_param(library, 'FileName');
            % 설치 폴더에 있어도 예제 전용 라이브러리 (example_libraries)는 편다.
            tf = startsWith(file, matlabroot, 'IgnoreCase', true) && ~contains(file, 'example_libraries');
        catch
            tf = true;
        end
    end

    function found = inner_ports(system)
        found = find_system(system, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.allVariants, 'BlockType', 'PMIOPort');
        order = zeros(1, numel(found));
        for p = 1:numel(found), order(p) = str2double(get_param(found{p}, 'Port')); end
        [~, sorted] = sort(order);
        found = reshape(found(sorted), 1, []);
    end

    function result = outer_ports(system, inner)
        % inner의 각 PMIOPort에 해당하는 바깥 포트 핸들.
        ports = get_param(system, 'PortHandles');
        left = 0;
        right = 0;
        result = zeros(1, numel(inner));
        for p = 1:numel(inner)
            if strcmpi(get_param(inner{p}, 'Side'), 'Left')
                left = left + 1;
                result(p) = ports.LConn(left);
            else
                right = right + 1;
                result(p) = ports.RConn(right);
            end
        end
    end

    function join_subsystem(system)
        inner = inner_ports(system);
        if isempty(inner), return, end
        outer = outer_ports(system, inner);
        variant = strcmp(get_param(system, 'Variant'), 'on');
        for p = 1:numel(inner)
            handles = get_param(inner{p}, 'PortHandles');
            port = [handles.RConn, handles.LConn];
            add_node(outer(p));
            if ~isempty(port), add_node(port(1)); unite(outer(p), port(1)); end
            if variant, join_variant(system, get_param(inner{p}, 'Name'), outer(p)); end
        end
    end

    function join_variant(system, port_name, outer)
        % 활성 선택 블록에서 같은 이름의 연결 포트를 찾아 합친다.
        for q = 1:numel(subsystems)
            block = subsystems{q};
            if ~strcmp(get_param(block, 'Parent'), system), continue, end
            choice_inner = inner_ports(block);
            choice_outer = outer_ports(block, choice_inner);
            for p = 1:numel(choice_inner)
                if strcmp(get_param(choice_inner{p}, 'Name'), port_name)
                    add_node(choice_outer(p));
                    unite(outer, choice_outer(p));
                end
            end
        end
    end

    function join_labels()
        % 같은 하위 시스템에서 이름이 같은 Connection Label은 한 마디다.
        seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
        for q = 1:numel(leaves)
            if ~strcmp(get_param(leaves{q}, 'BlockType'), 'ConnectionLabel') && ~contains(get_param(leaves{q}, 'ReferenceBlock'), 'Connection Label'), continue, end
            label = '';
            for field = {'Label', 'label', 'Tag'}
                try, label = get_param(leaves{q}, field{1}); break, catch, end
            end
            handles = get_param(leaves{q}, 'PortHandles');
            port = [handles.LConn, handles.RConn];
            if isempty(label) || isempty(port), warnings = [warnings 'Connection Label 이름 못 읽음; ']; continue, end
            add_node(port(1));
            key = [get_param(leaves{q}, 'Parent') '//' label];
            if isKey(seen, key), unite(seen(key), port(1)); else, seen(key) = port(1); end
        end
    end

    function join_buses(report)
        % 같은 버스 마디에 붙은 Simscape Bus의 이름이 같은 요소를 합친다.
        seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
        for q = 1:numel(leaves)
            if ~strcmp(get_param(leaves{q}, 'BlockType'), 'SimscapeBus') && ~contains(get_param(leaves{q}, 'ReferenceBlock'), 'Simscape Bus'), continue, end
            handles = get_param(leaves{q}, 'PortHandles');
            text = '';
            for field = {'HierarchyStrings', 'HierStrings'}
                try, text = get_param(leaves{q}, field{1}); break, catch, end
            end
            elements = strsplit(char(text), ';');
            elements = elements(~cellfun(@isempty, elements));
            left = handles.LConn;
            right = handles.RConn;
            if numel(left) == 1 && numel(right) == numel(elements)
                bus = left; members = right;
            elseif numel(right) == 1 && numel(left) == numel(elements)
                bus = right; members = left;
            else
                if report, warnings = [warnings 'Simscape Bus 요소를 못 나눔 (' clean(leaves{q}) '); ']; end
                continue
            end
            add_node(bus);
            for i = 1:numel(members)
                add_node(members(i));
                key = sprintf('%.17g//%s', find_root(bus), strtrim(elements{i}));
                if isKey(seen, key), unite(seen(key), members(i)); else, seen(key) = members(i); end
            end
        end
    end

    function write_block(block)
        reference = clean(get_param(block, 'ReferenceBlock'));
        type = get_param(block, 'BlockType');
        if strcmp(type, 'PMIOPort'), return, end
        fprintf(fid, '### %s\n', clean(block));
        if isempty(reference)
            fprintf(fid, 'type: %s\n', type);
            kinds{end + 1} = ['BlockType:' type];
        else
            fprintf(fid, 'library: %s\n', reference);
            kinds{end + 1} = reference;
        end
        if strcmp(get_param(block, 'Commented'), 'through'), fprintf(fid, '  (통과로 주석 처리됨)\n'); end
        dialog = get_param(block, 'DialogParameters');
        if strcmp(type, 'Scope'), dialog = []; end
        if strcmp(type, 'SimscapeProbe')
            write_battery_probe(block);
        end
        % 수동 스위치의 위치는 대화 상자 매개변수 목록에서 빠질 수 있다.
        if strcmp(type, 'ManualSwitch') && ~isfield(dialog, 'CurrentSetting')
            write_parameters(block, {'CurrentSetting'});
        end
        if isstruct(dialog), write_parameters(block, reshape(fieldnames(dialog), 1, [])); end
        try, fprintf(fid, '  (ssc 부품: %s)\n', get_param(block, 'SourceFile')); catch, end
        if any(strcmp(type, {'FromWorkspace', 'FromFile'})) || contains(reference, 'Signal Editor')
            write_source_data(block, type);
        end
        handles = get_param(block, 'PortHandles');
        write_ports('L', handles.LConn);
        write_ports('R', handles.RConn);
    end

    function write_battery_probe(block)
        % BoundBlock은 모델 안의 SID다. 신호 이름을 바꾸어도 연결한 부품과 변수 순서를 보존한다.
        try
            sid = char(get_param(block, 'BoundBlock'));
            if isempty(regexp(sid, '^\d+$', 'once')), error('probe:target', '대상 번호를 읽지 못했습니다.'); end
            target = getfullname(Simulink.ID.getHandle([model ':' sid]));
            if ~strcmp(clean(get_param(target, 'ReferenceBlock')), 'batt_lib/Cells/Battery Equivalent Circuit'), return, end
            raw = strtrim(char(get_param(block, 'Variables')));
            names = battery_probe_names(raw);
            handles = get_param(block, 'PortHandles');
            if isempty(names) || numel(names) ~= numel(handles.Outport)
                error('probe:variables', '전지 탐침의 출력 순서를 읽지 못했습니다.');
            end
            fprintf(fid, '  ProbeTarget: %s\n', clean(target));
            fprintf(fid, '  ProbeVariables: %s\n', strjoin(names, ','));
        catch
            % 읽지 못한 정보를 과거 예제의 연결로 대체하지 않는다.
            fprintf(fid, '  ProbeTarget: ?\n');
        end
    end

    function write_parameters(block, names)
        noise = '^(OutMin|OutMax|ParamMin|ParamMax|LockScale|RndMeth|SaturateOnIntegerOverflow|InputSameDT|.*DataTypeStr|CodeGenFcn.*|RTW.*|StateMustResolve.*|StateStorageClass|LibraryVersion|LogicDataType|Hdl.*|SchemaVersion|ClassName|IntermediateResults.*|SubsystemReference.*)$';
        for i = 1:numel(names)
            name = names{i};
            if ~isempty(regexp(name, '(_unit|_specify|_priority|_nominal_value|_nominal_specify|_nominal_unit|_conf)$', 'once')), continue, end
            if ~isempty(regexp(name, noise, 'once')), continue, end
            try, value = get_param(block, name); catch, continue, end
            if ~ischar(value) && ~isstring(value), continue, end
            text = clean(value);
            if isempty(text), continue, end
            try
                resolved = slResolve(char(value), get_param(block, 'Parent'));
                shown = show(resolved, block, name);
                if ~isempty(shown) && ~strcmp(shown, text) && ~isequal(str2double(text), resolved), text = sprintf('%s = %s', text, shown); end
            catch
            end
            text = [text suffix(block, [name '_unit'], ' [', ']')]; %#ok<AGROW>
            specified = suffix(block, [name '_specify'], ' (specify ', '');
            if ~isempty(specified)
                text = [text specified suffix(block, [name '_priority'], ', ', '') ')']; %#ok<AGROW>
            end
            fprintf(fid, '  %s: %s\n', name, text);
        end
    end

    function text = suffix(block, name, before, after)
        text = '';
        try, text = [before char(string(get_param(block, name))) after]; catch, end
    end

    function text = show(value, block, name)
        text = '';
        if isa(value, 'Simulink.Parameter'), value = value.Value; end
        if isa(value, 'simscape.Value')
            text = [show(value.value(char(string(value.unit))), block, name) ' ' char(string(value.unit))];
        elseif isenum(value)
            text = sprintf('%s (%s)', strjoin(string(value), ','), class(value));
        elseif isnumeric(value) || islogical(value)
            if numel(value) > 400
                text = sprintf('크기 %s, 값은 data/%s', mat2str(size(value)), write_array(value, block, name));
            elseif ismatrix(value)
                text = mat2str(double(value), 17);
            else
                text = sprintf('reshape(%s, %s)', mat2str(double(value(:)'), 17), mat2str(size(value)));
            end
        elseif isstruct(value)
            text = jsonencode(value);
            if numel(text) > 20000, text = sprintf('struct (필드 %s)', strjoin(fieldnames(value), ',')); end
        elseif ischar(value) || isstring(value)
            text = char(strjoin(string(value), ','));
        end
    end

    function file = write_array(value, block, name)
        if ~isfolder(data_folder), mkdir(data_folder); end
        file = [regexprep([strrep(block, [model '/'], '') '_' name], '[^\w가-힣]+', '_') '.csv'];
        if numel(file) > 120, file = [file(1:60) '_' file(end - 50:end)]; end
        header = '';
        if ~ismatrix(value)
            header = sprintf('# 크기 %s, 아래는 (첫 차원) x (나머지)\n', mat2str(size(value)));
            value = reshape(value, size(value, 1), []);
        end
        target = fopen(fullfile(data_folder, file), 'w', 'n', 'UTF-8');
        fprintf(target, '%s', header);
        fprintf(target, [strjoin(repmat({'%.17g'}, 1, size(value, 2)), ',') '\n'], double(value)');
        fclose(target);
    end

    function write_source_data(block, type)
        try
            if strcmp(type, 'FromWorkspace')
                dump_series(slResolve(get_param(block, 'VariableName'), get_param(block, 'Parent')), block, 'FromWorkspace');
            else
                contents = load(get_param(block, 'FileName'));
                fields = fieldnames(contents);
                for i = 1:numel(fields), dump_series(contents.(fields{i}), block, fields{i}); end
            end
        catch e
            fprintf(fid, '  (자료를 못 읽음: %s)\n', clean(e.message));
            warnings = [warnings '자료 못 읽음 ' clean(block) '; '];
        end
    end

    function dump_series(value, block, name)
        if isa(value, 'Simulink.SimulationData.Dataset')
            for i = 1:value.numElements
                element = value.getElement(i);
                if isa(element, 'Simulink.SimulationData.Signal'), element = element.Values; end
                dump_series(element, block, sprintf('%s_%d', name, i));
            end
        elseif isa(value, 'timeseries')
            samples = double(value.Data);
            if size(samples, 1) ~= numel(value.Time), samples = reshape(samples, [], numel(value.Time))'; end
            fprintf(fid, '  자료 %s (%s): data/%s (첫 열은 시각)\n', name, clean(value.Name), write_array([value.Time, samples], block, name));
        elseif isstruct(value) && isfield(value, 'signals')
            for i = 1:numel(value.signals)
                samples = double(value.signals(i).values);
                if isempty(value.time), table_values = samples; else, table_values = [value.time(:), reshape(samples, numel(value.time), [])]; end
                fprintf(fid, '  자료 %s: data/%s (첫 열은 시각)\n', name, write_array(table_values, block, sprintf('%s_%d', name, i)));
            end
        elseif istimetable(value)
            fprintf(fid, '  자료 %s: data/%s (첫 열은 시각)\n', name, write_array([seconds(value.Properties.RowTimes), double(value{:, :})], block, name));
        elseif isnumeric(value)
            fprintf(fid, '  자료 %s: data/%s (From Workspace 행렬은 첫 열이, From File 행렬은 첫 행이 시각)\n', name, write_array(value, block, name));
        end
    end

    function write_ports(side, handles)
        for i = 1:numel(handles)
            if ~isKey(parent, handles(i))
                fprintf(fid, '  %s%d: (연결 없음)\n', side, i);
                continue
            end
            r = find_root(handles(i));
            if ~isKey(roots, r), roots(r) = roots.Count + 1; end
            fprintf(fid, '  %s%d: n%d\n', side, i, roots(r));
        end
    end

    function write_stateflow()
        machine = find(sfroot, '-isa', 'Stateflow.Machine', 'Name', model);
        if isempty(machine), return, end
        functions = machine.find('-isa', 'Stateflow.EMChart');
        for i = 1:numel(functions)
            fprintf(fid, '\n## MATLAB Function: %s\nsample time: %s, update: %s\n%s\n', clean(functions(i).Path), functions(i).SampleTime, functions(i).ChartUpdate, functions(i).Script);
            write_chart_data(functions(i));
        end
        for class_name = {'Stateflow.Chart', 'Stateflow.StateTransitionTableChart', 'Stateflow.TruthTableChart'}
            charts = machine.find('-isa', class_name{1});
            for i = 1:numel(charts), write_chart(charts(i)); end
        end
    end

    function write_chart(chart)
        fprintf(fid, '\n## Stateflow: %s\nsample time: %s, update: %s, action language: %s, decomposition: %s\n', clean(chart.Path), ...
            get_or(chart, 'SampleTime'), get_or(chart, 'ChartUpdate'), get_or(chart, 'ActionLanguage'), get_or(chart, 'Decomposition'));
        for item = reshape(chart.find('-isa', 'Stateflow.State'), 1, [])
            fprintf(fid, 'state [%s] %s, decomposition %s:\n%s\n', clean([item.Path '/' item.Name]), item.Type, item.Decomposition, indent(item.LabelString));
        end
        for item = reshape(chart.find('-isa', 'Stateflow.EMFunction'), 1, []), fprintf(fid, 'function:\n%s\n', indent(item.Script)); end
        for item = reshape(chart.find('-isa', 'Stateflow.Function'), 1, []), fprintf(fid, 'graphical function: %s\n', item.LabelString); end
        for item = reshape(chart.find('-isa', 'Stateflow.Junction'), 1, []), fprintf(fid, 'junction %d type %s\n', item.Id, item.Type); end
        for item = reshape(chart.find('-isa', 'Stateflow.Transition'), 1, [])
            fprintf(fid, 'transition #%d %s -> %s: %s\n', item.ExecutionOrder, end_name(item.Source), end_name(item.Destination), clean(item.LabelString));
        end
        write_chart_data(chart);
    end

    function write_chart_data(chart)
        for item = reshape(chart.find('-isa', 'Stateflow.Data'), 1, [])
            fprintf(fid, 'data %s scope=%s port=%s init=%s type=%s\n', item.Name, item.Scope, mat2str(double(item.Port)), clean(item.Props.InitialValue), item.DataType);
        end
    end

    function write_workspace(title, workspace)
        if isempty(workspace), return, end
        variables = workspace.whos;
        if isempty(variables), return, end
        fprintf(fid, '\n## %s\n', title);
        for i = 1:numel(variables)
            write_variable(variables(i).name, workspace.getVariable(variables(i).name));
        end
    end

    function write_base()
        variables = evalin('base', 'whos');
        if isempty(variables), return, end
        fprintf(fid, '\n## 기본 작업 공간 변수\n');
        for i = 1:numel(variables)
            write_variable(variables(i).name, evalin('base', variables(i).name));
        end
    end

    function write_variable(name, value)
        try, text = show(value, 'workspace', name); catch, text = ''; end
        if isempty(text), text = sprintf('(%s %s)', class(value), mat2str(size(value))); end
        fprintf(fid, '%s = %s\n', name, clean(text));
    end

    function add_node(h)
        if ~isKey(parent, h), parent(h) = h; end
    end

    function r = find_root(h)
        r = h;
        while parent(r) ~= r, r = parent(r); end
    end

    function unite(a, b)
        ra = find_root(a);
        rb = find_root(b);
        if ra ~= rb, parent(rb) = ra; end
    end
end

function names = battery_probe_names(raw)
% 구형 목록 또는 단위 재정의가 없는 새 설정만 해석한다. 순서는 원본 그대로다.
names = {};
if isempty(regexp(raw, '^\{.+\}$', 'once')), return, end
item = '[A-Za-z]\w*';
plain = ['^\{\s*' item '(\s*,\s*' item ')*\s*\}$'];
if ~isempty(regexp(raw, plain, 'once'))
    names = regexp(raw, item, 'match');
    return
end
entry = ['"(' item ')"\s*:\s*\{\s*"Probing"\s*:\s*"ON"\s*\}'];
if isempty(regexp(raw, ['^\{\s*' entry '(\s*,\s*' entry ')*\s*\}$'], 'once')), return, end
fields = regexp(raw, entry, 'tokens');
names = cellfun(@(field) field{1}, fields, 'UniformOutput', false);
end

function text = end_name(item)
if isempty(item)
    text = '(기본)';
elseif isa(item, 'Stateflow.Junction')
    text = sprintf('junction %d', item.Id);
else
    text = item.Name;
end
end

function text = get_or(item, name)
try, text = char(item.(name)); catch, text = ''; end
end

function text = clean(text)
% 여러 줄 문자 배열도 한 줄로 만든다.
text = regexprep(char(strjoin(string(cellstr(char(text))), ' ')), '\s+', ' ');
end

function text = indent(text)
text = ['    ' strrep(strrep(char(text), sprintf('\r'), ''), newline, [newline '    '])];
end
