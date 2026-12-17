function count = lib_driveline_transmission_structure(output_folder)
% 작업 폴더 lib_driveline: sdl_lib/Transmissions의 변속기 7종 내부 구조 (하위 블록, 매개변수, 연결)를 표로 쓴다.
% 변속기 블록은 기존 Driveline 블록 (클러치, 유성 기어, 관성 등)을 짜 맞춘 하위 시스템이다.
% Nuri는 이 표를 보고 같은 연결의 합성 부품을 만든다.
% 사용: lib_driveline_transmission_structure() -> <저장소>/local/ssc/lib_driveline_transmissions/
%   blocks.csv: 변속기, 하위 블록 경로, 참조 블록 (ReferenceBlock 또는 SourceFile)
%   parameters.csv: 하위 블록 경로, 매개변수 이름, 값, 단위
%   connections.csv: 변속기, 연결 번호, 블록 경로, 포트 이름
% local/은 커밋하지 않는다. 돌려주는 값: 하위 블록 수.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc', 'lib_driveline_transmissions');
end
if ~isfolder(output_folder)
    mkdir(output_folder);
end
load_system('sdl_lib');
transmissions = find_system('sdl_lib/Transmissions', 'SearchDepth', 1, 'BlockType', 'SubSystem');
% find_system은 'sdl_lib/Transmissions' 자신도 돌려준다. 변속기 7종만 남긴다.
transmissions = transmissions(~strcmp(transmissions, 'sdl_lib/Transmissions'));
block_file = fopen(fullfile(output_folder, 'blocks.csv'), 'w');
parameter_file = fopen(fullfile(output_folder, 'parameters.csv'), 'w');
connection_file = fopen(fullfile(output_folder, 'connections.csv'), 'w');
fprintf(block_file, 'transmission,block,reference\n');
fprintf(parameter_file, 'block,parameter,value,unit\n');
fprintf(connection_file, 'transmission,connection,block,port\n');
count = 0;
for k = 1:numel(transmissions)
    transmission = transmissions{k};
    blocks = find_system(transmission, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
    for n = 1:numel(blocks)
        block = blocks{n};
        if strcmp(block, transmission)
            continue
        end
        reference = '';
        try
            reference = get_param(block, 'ReferenceBlock');
        catch
        end
        try
            if isempty(reference)
                reference = get_param(block, 'SourceFile');
            end
        catch
        end
        fprintf(block_file, '"%s","%s","%s"\n', clean(transmission), clean(block), clean(reference));
        count = count + 1;
        parameters = get_param(block, 'DialogParameters');
        if isempty(parameters)
            continue
        end
        names = fieldnames(parameters);
        for p = 1:numel(names)
            name = names{p};
            if endsWith(name, '_unit') || endsWith(name, '_conf')
                continue
            end
            unit = '';
            if isfield(parameters, [name '_unit'])
                unit = get_param(block, [name '_unit']);
            end
            fprintf(parameter_file, '"%s","%s","%s","%s"\n', clean(block), name, ...
                clean(char(string(get_param(block, name)))), clean(char(string(unit))));
        end
    end
    % 물리 연결: 연결선마다 이어진 블록과 포트를 적는다.
    lines = find_system(transmission, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'FindAll', 'on', 'Type', 'line');
    for n = 1:numel(lines)
        % 갈라지는 선은 DstPortHandle이 열 벡터다. 두 값을 한 열로 모은다.
        source_handles = get_param(lines(n), 'SrcPortHandle');
        destination_handles = get_param(lines(n), 'DstPortHandle');
        handles = [source_handles(:); destination_handles(:)];
        for h = handles(handles > 0)'
            parent = get_param(h, 'Parent');
            port = sprintf('%s%d', get_param(h, 'PortType'), get_param(h, 'PortNumber'));
            fprintf(connection_file, '"%s",%d,"%s","%s"\n', clean(transmission), n, clean(parent), port);
        end
    end
end
fclose(block_file);
fclose(parameter_file);
fclose(connection_file);
fprintf('변속기 하위 블록 %d개를 %s에 썼다.\n', count, output_folder);
end

function text = clean(text)
text = strrep(strrep(char(text), newline, ' '), '"', '''');
end
