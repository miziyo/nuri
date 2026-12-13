function netlist(model_file, output_file)
% 054 시운전: Simscape 모델의 넷리스트를 텍스트로 쓴다.
% 블록마다: 경로, 라이브러리 블록, 대화 상자 매개변수 (식과 계산한 값), 포트별 마디 번호.
% 물리 연결선은 포트 핸들의 합집합으로 마디를 만든다. 하위 시스템의 연결 포트 (PMIOPort)는
% 바깥 하위 시스템 포트와 같은 마디로 합친다. Simulink 신호선은 "신호" 절에 출발 → 도착으로 쓴다.
[~, model] = fileparts(model_file);
load_system(model_file);
set_param(model, 'SimulationCommand', 'update');
fid = fopen(output_file, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, '# %s\nsolver %s, stop %s, reltol %s, abstol %s, maxstep %s\n\n', model, get_param(model, 'Solver'), ...
    get_param(model, 'StopTime'), get_param(model, 'RelTol'), get_param(model, 'AbsTol'), get_param(model, 'MaxStep'));

% 마디: 포트 핸들 -> 대표 핸들 (합집합 찾기).
parent = containers.Map('KeyType', 'double', 'ValueType', 'double');
lines = find_system(model, 'FindAll', 'on', 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'Type', 'line');
% 물리 연결선은 Src/Dst가 없으므로 블록의 PortConnectivity (물리 포트의 DstPort는 상대 포트 핸들)를 쓴다.
all_blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'Type', 'block');
for b = 1:numel(all_blocks)
    handles = get_param(all_blocks{b}, 'PortHandles');
    connectivity = get_param(all_blocks{b}, 'PortConnectivity');
    physical = [reshape(handles.LConn, 1, []), reshape(handles.RConn, 1, [])];
    for c = 1:numel(connectivity)
        tokens = regexp(connectivity(c).Type, '^(LConn|RConn)(\d+)$', 'tokens');
        if isempty(tokens)
            continue
        end
        index = str2double(tokens{1}{2});
        if strcmp(tokens{1}{1}, 'LConn')
            own = handles.LConn(index);
        else
            own = handles.RConn(index);
        end
        add_node(own);
        for other = reshape(connectivity(c).DstPort, 1, [])
            if other > 0 && ishandle(other)
                add_node(other);
                unite(own, other);
            end
        end
    end
    if isempty(physical)
        continue
    end
end
% 하위 시스템 연결 포트: 바깥 포트 i (LConn 또는 RConn) <-> 안쪽 PMIOPort (Port = 번호, Side).
subsystems = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'BlockType', 'SubSystem');
for s = 1:numel(subsystems)
    if ~isempty(get_param(subsystems{s}, 'ReferenceBlock'))
        continue
    end
    ports = get_param(subsystems{s}, 'PortHandles');
    inner = find_system(subsystems{s}, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'BlockType', 'PMIOPort');
    left = 0;
    right = 0;
    order = zeros(1, numel(inner));
    for p = 1:numel(inner)
        order(p) = str2double(get_param(inner{p}, 'Port'));
    end
    [~, sorted] = sort(order);
    for p = sorted
        inner_handles = get_param(inner{p}, 'PortHandles');
        inner_port = inner_handles.RConn;
        if isempty(inner_port)
            inner_port = inner_handles.LConn;
        end
        if strcmp(get_param(inner{p}, 'Side'), 'Left')
            left = left + 1;
            outer = ports.LConn(left);
        else
            right = right + 1;
            outer = ports.RConn(right);
        end
        add_node(outer);
        add_node(inner_port(1));
        unite(outer, inner_port(1));
    end
end

roots = containers.Map('KeyType', 'double', 'ValueType', 'double');
blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'Type', 'block');
fprintf(fid, '## 블록\n');
for b = 1:numel(blocks)
    block = blocks{b};
    reference = strrep(get_param(block, 'ReferenceBlock'), newline, ' ');
    type = get_param(block, 'BlockType');
    if any(strcmp(type, {'PMIOPort', 'SubSystem'})) && isempty(reference)
        continue
    end
    fprintf(fid, '### %s\n', strrep(block, newline, ' '));
    if isempty(reference)
        fprintf(fid, 'type: %s\n', type);
    else
        fprintf(fid, 'library: %s\n', reference);
    end
    dialog = get_param(block, 'DialogParameters');
    if isstruct(dialog)
        names = fieldnames(dialog);
        if strcmp(type, 'Scope') || contains(reference, 'Solver Configuration')
            names = {};
        end
        for n = 1:numel(names)
            % 단위, 활성 여부, 우선순위는 본 매개변수 줄에 붙여 쓴다.
            if ~isempty(regexp(names{n}, '(_unit|_specify|_priority|_nominal_value|_nominal_specify|_conf)$', 'once'))
                continue
            end
            value = get_param(block, names{n});
            if ~ischar(value)
                continue
            end
            text = value;
            try
                resolved = slResolve(value, get_param(block, 'Parent'));
                if isnumeric(resolved) || islogical(resolved)
                    text = sprintf('%s = %s', value, mat2str(resolved, 17));
                end
            catch
            end
            unit_name = [names{n} '_unit'];
            if isfield(dialog, unit_name)
                text = sprintf('%s [%s]', text, get_param(block, unit_name));
            end
            specify_name = [names{n} '_specify'];
            if isfield(dialog, specify_name)
                text = sprintf('%s (specify %s', text, get_param(block, specify_name));
                priority_name = [names{n} '_priority'];
                if isfield(dialog, priority_name)
                    text = sprintf('%s, %s', text, get_param(block, priority_name));
                end
                text = [text ')'];
            end
            fprintf(fid, '  %s: %s\n', names{n}, text);
        end
    end
    handles = get_param(block, 'PortHandles');
    write_ports(fid, 'L', handles.LConn);
    write_ports(fid, 'R', handles.RConn);
end

fprintf(fid, '\n## 신호\n');
for k = 1:numel(lines)
    source = get_param(lines(k), 'SrcPortHandle');
    if source <= 0 || is_physical(source)
        continue
    end
    destinations = get_param(lines(k), 'DstPortHandle');
    destinations = reshape(destinations, 1, []);
    for d = destinations(destinations > 0)
        fprintf(fid, '%s:%d -> %s:%d\n', strrep(get_param(source, 'Parent'), newline, ' '), get_param(source, 'PortNumber'), ...
            strrep(get_param(d, 'Parent'), newline, ' '), get_param(d, 'PortNumber'));
    end
end

    function add_node(h)
        if ~isKey(parent, h)
            parent(h) = h;
        end
    end

    function r = find_root(h)
        r = h;
        while parent(r) ~= r
            r = parent(r);
        end
    end

    function unite(a, b)
        ra = find_root(a);
        rb = find_root(b);
        if ra ~= rb
            parent(rb) = ra;
        end
    end

    function write_ports(fid, side, port_handles)
        for i = 1:numel(port_handles)
            h = port_handles(i);
            if ~isKey(parent, h)
                fprintf(fid, '  %s%d: (연결 없음)\n', side, i);
                continue
            end
            r = find_root(h);
            if ~isKey(roots, r)
                roots(r) = roots.Count + 1;
            end
            fprintf(fid, '  %s%d: n%d\n', side, i, roots(r));
        end
    end
end

function tf = is_physical(h)
type = get_param(h, 'PortType');
tf = any(strcmp(type, {'connection', 'lconn', 'rconn'}));
end
