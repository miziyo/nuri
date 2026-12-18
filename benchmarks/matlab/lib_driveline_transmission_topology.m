function count = lib_driveline_transmission_topology(output_folder)
% 작업 폴더 lib_driveline: 변속기 7종의 물리 연결망과 마스크 값을 표로 쓴다.
% lib_driveline_transmission_structure.m의 connections.csv는 갈라진 선의 끝점을 잃고
% 포트 이름이 connection1/2뿐이라 유성 기어의 S/R/C를 가릴 수 없다. 이 스크립트가 그것을 채운다.
% 사용: lib_driveline_transmission_topology() -> <저장소>/local/ssc/lib_driveline_transmissions/
%   nets.csv: 변속기, 연결망 번호, 블록 경로, 포트 (LConn k / RConn k / 부품 포트 이름)
%   masks.csv: 블록 경로, 마스크 변수 이름, 식, 계산한 값
% local/은 커밋하지 않는다. 돌려주는 값: 연결망 수.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc', 'lib_driveline_transmissions');
end
if ~isfolder(output_folder)
    mkdir(output_folder);
end
load_system('sdl_lib');
transmissions = find_system('sdl_lib/Transmissions', 'SearchDepth', 1, 'BlockType', 'SubSystem');
transmissions = transmissions(~strcmp(transmissions, 'sdl_lib/Transmissions'));
net_file = fopen(fullfile(output_folder, 'nets.csv'), 'w');
mask_file = fopen(fullfile(output_folder, 'masks.csv'), 'w');
fprintf(net_file, 'transmission,net,block,port\n');
fprintf(mask_file, 'block,variable,expression,value\n');
count = 0;
for k = 1:numel(transmissions)
    transmission = transmissions{k};
    write_masks(mask_file, transmission);
    count = count + write_nets(net_file, transmission);
end
fclose(net_file);
fclose(mask_file);
fprintf('변속기 연결망 %d개를 %s에 썼다.\n', count, output_folder);
end

function count = write_nets(net_file, transmission)
% 물리 포트를 마디로, 선을 가지로 보고 이어진 포트끼리 한 연결망으로 묶는다.
blocks = find_system(transmission, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
handles = [];
names = {};
owners = {};
for n = 1:numel(blocks)
    block = blocks{n};
    if strcmp(block, transmission)
        continue
    end
    ports = get_param(block, 'PortHandles');
    groups = {'LConn', 'RConn'};
    for g = 1:numel(groups)
        list = ports.(groups{g});
        for j = 1:numel(list)
            handles(end + 1) = list(j); %#ok<AGROW>
            names{end + 1} = sprintf('%s%d', groups{g}, j); %#ok<AGROW>
            owners{end + 1} = block; %#ok<AGROW>
        end
    end
end
labels = 1:numel(handles);
% 물리 선의 SrcPortHandle/DstPortHandle은 끝점 하나만 담을 때가 있다.
% 그래서 포트마다 그 포트의 선 나무 전체 (부모, 가지)를 모으고, 같은 나무의 포트를 한 연결망으로 묶는다.
trees = cell(1, numel(handles));
for n = 1:numel(handles)
    line = get_param(handles(n), 'Line');
    if line > 0
        trees{n} = line_tree(line);
    end
end
for n = 1:numel(handles)
    if isempty(trees{n})
        continue
    end
    for j = n + 1:numel(handles)
        if ~isempty(trees{j}) && any(ismember(trees{n}, trees{j}))
            merged = labels([n j]);
            labels(ismember(labels, merged)) = min(merged);
        end
    end
end
% 하위 시스템 경계의 연결 포트 (PMIOPort) 안팎도 같은 마디다.
for n = 1:numel(blocks)
    block = blocks{n};
    if strcmp(block, transmission) || ~strcmp(get_param(block, 'BlockType'), 'PMIOPort')
        continue
    end
    parent = get_param(block, 'Parent');
    if strcmp(parent, transmission)
        continue
    end
    side = get_param(block, 'Side');
    number = str2double(get_param(block, 'Port'));
    % 바깥 포트 번호 = 같은 쪽 PMIOPort 가운데 Port 값 순위.
    siblings = find_system(parent, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
        'BlockType', 'PMIOPort', 'Side', side);
    numbers = cellfun(@(name) str2double(get_param(name, 'Port')), siblings);
    rank = sum(numbers < number) + 1;
    parent_ports = get_param(parent, 'PortHandles');
    if strcmp(side, 'Left')
        outer = parent_ports.LConn;
    else
        outer = parent_ports.RConn;
    end
    inner = get_param(block, 'PortHandles');
    pair = find(ismember(handles, [inner.RConn(:); inner.LConn(:); outer(min(rank, numel(outer)))]));
    if numel(pair) > 1
        target = min(labels(pair));
        labels(ismember(labels, labels(pair))) = target;
    end
end
unique_labels = unique(labels);
count = numel(unique_labels);
for n = 1:numel(unique_labels)
    members = find(labels == unique_labels(n));
    for j = members
        fprintf(net_file, '"%s",%d,"%s","%s"\n', clean(transmission), n, clean(owners{j}), names{j});
    end
end
end

function members = line_tree(line)
% 선에서 시작해 부모와 가지를 모두 따라가 선 나무의 선 목록을 돌려준다.
% 물리 선의 LineChildren에는 자기 자신이나 부모가 들어 있을 수 있어 방문 목록으로 무한 반복을 막는다.
members = [];
stack = line;
while ~isempty(stack)
    current = stack(end);
    stack(end) = [];
    if current <= 0 || any(members == current)
        continue
    end
    members(end + 1) = current; %#ok<AGROW>
    parent = get_param(current, 'LineParent');
    children = get_param(current, 'LineChildren');
    stack = [stack; parent(:); children(:)]; %#ok<AGROW>
end
end

function write_masks(mask_file, transmission)
% 마스크가 있는 블록마다 변수 이름, 식, 계산한 값을 적는다 (기어별 클러치 표 포함).
blocks = find_system(transmission, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Mask', 'on');
for n = 1:numel(blocks)
    block = blocks{n};
    mask_names = get_param(block, 'MaskNames');
    mask_values = get_param(block, 'MaskValues');
    evaluated = struct('Name', {}, 'Value', {});
    try
        evaluated = get_param(block, 'MaskWSVariables');
    catch
    end
    for j = 1:numel(mask_names)
        value = '';
        match = find(strcmp({evaluated.Name}, mask_names{j}), 1);
        if ~isempty(match)
            value = text_of(evaluated(match).Value);
        end
        fprintf(mask_file, '"%s","%s","%s","%s"\n', clean(block), mask_names{j}, clean(mask_values{j}), clean(value));
    end
    % 마스크 변수가 아닌 작업 공간 값 (마스크 초기화에서 만든 값)도 적는다.
    for j = 1:numel(evaluated)
        if any(strcmp(mask_names, evaluated(j).Name))
            continue
        end
        fprintf(mask_file, '"%s","%s","","%s"\n', clean(block), evaluated(j).Name, clean(text_of(evaluated(j).Value)));
    end
end
end

function text = text_of(value)
% 값을 한 줄 글로 바꾼다.
try
    if iscell(value)
        parts = cellfun(@text_of, value, 'UniformOutput', false);
        text = ['{' strjoin(parts, ' | ') '}'];
    elseif isnumeric(value) || islogical(value)
        text = mat2str(value, 8);
    else
        text = char(string(value));
    end
catch
    text = '?';
end
end

function text = clean(text)
text = strrep(strrep(char(text), newline, ' '), '"', '''');
end
