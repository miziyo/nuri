function run_queue(lanes)
% 라이브러리 작업 폴더가 쌓아 둔 MATLAB 기준 데이터 작업을 PC에서 한 번에 돌린다.
% 사용: run_queue()                      -> queue/lib_*.txt 모두
%       run_queue({'lib_driveline'})     -> 그 작업 폴더만
% 큐 파일 (queue/<작업 폴더>.txt): 한 줄에 MATLAB 식 하나 (예: simscape_driveline_springs()).
%   '%'로 시작하는 줄과 빈 줄은 건너뛴다. 클라우드 스레드가 줄을 덧붙인다.
% 끝난 식은 queue/<작업 폴더>.done.txt에 적는다. 같은 식은 다시 돌지 않는다.
% 실패한 식은 queue/<작업 폴더>.failed.txt에 오류와 함께 적고 다음 식으로 넘어간다.
% 돌린 뒤 benchmarks/data의 새 CSV와 done/failed 파일을 커밋한다.

here = fileparts(mfilename('fullpath'));
addpath(here);
queue_folder = fullfile(here, 'queue');
if nargin < 1 || isempty(lanes)
    listing = dir(fullfile(queue_folder, 'lib_*.txt'));
    lanes = {};
    for k = 1:numel(listing)
        name = listing(k).name;
        if endsWith(name, '.done.txt') || endsWith(name, '.failed.txt')
            continue
        end
        lanes{end + 1} = erase(name, '.txt'); %#ok<AGROW>
    end
end
for k = 1:numel(lanes)
    run_lane(queue_folder, lanes{k});
end
end

function run_lane(queue_folder, lane)
% 작업 폴더 하나의 큐를 돈다.
queue_file = fullfile(queue_folder, [lane '.txt']);
done_file = fullfile(queue_folder, [lane '.done.txt']);
failed_file = fullfile(queue_folder, [lane '.failed.txt']);
commands = read_lines(queue_file);
done = read_lines(done_file);
for k = 1:numel(commands)
    command = strtrim(commands{k});
    if isempty(command) || startsWith(command, '%')
        continue
    end
    if any(strcmp(done, command))
        continue
    end
    fprintf('[%s] %s\n', lane, command);
    started = tic;
    try
        evalin('base', command);
        append_line(done_file, command);
        fprintf('  끝 (%.1f s)\n', toc(started));
    catch failure
        append_line(failed_file, sprintf('%s  %% %s', command, failure.message));
        fprintf('  실패: %s\n', failure.message);
    end
    bdclose('all');
end
end

function lines = read_lines(path)
% 파일의 줄을 셀 배열로 읽는다. 파일이 없으면 빈 셀이다.
lines = {};
if isfile(path)
    lines = splitlines(fileread(path));
    lines = cellfun(@strtrim, lines, 'UniformOutput', false);
end
end

function append_line(path, text)
% 파일 끝에 한 줄을 덧붙인다.
file_id = fopen(path, 'a');
fprintf(file_id, '%s\n', text);
fclose(file_id);
end
