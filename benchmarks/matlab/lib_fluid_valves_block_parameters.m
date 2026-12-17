function lib_fluid_valves_block_parameters(output_file)
% 작업 폴더 lib_fluid_valves: 배정된 밸브·오리피스 블록의 대화 상자 매개변수 이름, 기본값, 단위를 CSV로 쓴다.
% 클라우드 스레드가 Simscape 비교 스크립트의 add_block 매개변수 이름을 정확히 쓰려고 쓴다.
% 사용: lib_fluid_valves_block_parameters()  -> local/ssc/lib_fluid_valves_block_parameters.csv
% 블록 목록은 docs/lanes/blocks.csv의 lane = lib_fluid_valves 줄이다. 라이브러리는 SimscapeFluids_lib (Simscape Fluids)와
% sh_lib (Fluids (Hydraulics))에서 찾는다. 한 블록 이름이 여러 곳에 있으면 모두 적는다.
% 열: block, library_path, component_path, parameter, value, unit, prompt.

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(output_file)
    % MathWorks 대화 상자 문구가 들어 있어 커밋하지 않는 local/에 쓴다.
    output_folder = fullfile(here, '..', '..', 'local', 'ssc');
    if ~isfolder(output_folder)
        mkdir(output_folder);
    end
    output_file = fullfile(output_folder, 'lib_fluid_valves_block_parameters.csv');
end
names = lane_block_names(fullfile(here, '..', '..', 'docs', 'lanes', 'blocks.csv'));
libraries = {'SimscapeFluids_lib', 'sh_lib'};
paths = {};
for k = 1:numel(libraries)
    try
        load_system(libraries{k});
        found = find_system(libraries{k}, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'block');
        paths = [paths; found]; %#ok<AGROW>
    catch problem
        warning('library %s: %s', libraries{k}, problem.message);
    end
end
file_id = fopen(output_file, 'w');
fprintf(file_id, 'block,library_path,component_path,parameter,value,unit,prompt\n');
for k = 1:numel(paths)
    path = paths{k};
    block_name = strrep(get_param(path, 'Name'), newline, ' ');
    if ~any(strcmp(names, block_name))
        continue
    end
    component = '';
    try
        component = get_param(path, 'ComponentPath');
    catch
    end
    parameters = get_param(path, 'DialogParameters');
    if isempty(parameters)
        continue
    end
    fields = fieldnames(parameters);
    for j = 1:numel(fields)
        parameter = fields{j};
        if endsWith(parameter, '_unit') || endsWith(parameter, '_conf')
            continue
        end
        value = value_text(path, parameter);
        unit = '';
        if isfield(parameters, [parameter '_unit'])
            unit = value_text(path, [parameter '_unit']);
        end
        prompt = parameters.(parameter).Prompt;
        fprintf(file_id, '%s,%s,%s,%s,%s,%s,%s\n', quoted(block_name), quoted(path), quoted(component), ...
            quoted(parameter), quoted(value), quoted(unit), quoted(prompt));
    end
end
fclose(file_id);
end

function names = lane_block_names(blocks_csv)
% blocks.csv에서 lane = lib_fluid_valves인 줄의 block 열을 읽는다.
names = {};
lines = splitlines(fileread(blocks_csv));
for k = 2:numel(lines)
    line = strtrim(lines{k});
    if ~startsWith(line, '"lib_fluid_valves"')
        continue
    end
    parts = regexp(line, '"([^"]*)"', 'tokens');
    names{end + 1} = parts{end}{1}; %#ok<AGROW>
end
end

function text = value_text(path, parameter)
% 매개변수 값을 문자열로 돌려준다.
value = get_param(path, parameter);
if isnumeric(value) || islogical(value)
    text = mat2str(value);
else
    text = char(string(value));
end
end

function text = quoted(value)
% CSV 칸 하나를 큰따옴표로 감싼다. 안의 큰따옴표는 두 번 쓴다.
text = ['"' strrep(strrep(char(value), '"', '""'), newline, ' ') '"'];
end
