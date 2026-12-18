function count = lib_driveline_block_parameters(output_file)
% 작업 폴더 lib_driveline: sdl_lib의 모든 Simscape 블록 대화 상자 매개변수를 표로 쓴다.
% 비교 스크립트 (simscape_lib_driveline_*.m)가 쓸 매개변수 이름과 기본값을 확인하는 용도다.
% 사용: lib_driveline_block_parameters() -> <저장소>/local/ssc/lib_driveline_block_parameters.csv
% local/은 커밋하지 않는다. 열: 블록 경로, 매개변수 이름, 기본값, 단위 매개변수 값.
% 돌려주는 값: 적은 줄 수.

if nargin < 1 || isempty(output_file)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc');
    if ~isfolder(output_folder)
        mkdir(output_folder);
    end
    output_file = fullfile(output_folder, 'lib_driveline_block_parameters.csv');
end
load_system('sdl_lib');
blocks = find_system('sdl_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'BlockType', 'SimscapeBlock');
file_id = fopen(output_file, 'w');
fprintf(file_id, 'block,parameter,value,unit\n');
count = 0;
for k = 1:numel(blocks)
    block = blocks{k};
    parameters = get_param(block, 'DialogParameters');
    if isempty(parameters)
        continue
    end
    names = fieldnames(parameters);
    for n = 1:numel(names)
        name = names{n};
        if endsWith(name, '_unit') || endsWith(name, '_conf')
            continue
        end
        value = get_param(block, name);
        unit = '';
        if isfield(parameters, [name '_unit'])
            unit = get_param(block, [name '_unit']);
        end
        fprintf(file_id, '"%s","%s","%s","%s"\n', strrep(block, newline, ' '), name, ...
            strrep(char(string(value)), '"', ''''), char(string(unit)));
        count = count + 1;
    end
end
fclose(file_id);
fprintf('sdl_lib 매개변수 %d줄을 %s에 썼다.\n', count, output_file);
end
