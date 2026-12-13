function info = reference(example, model, setup, signals, output_times, output_file, tolerance)
% 054 시운전: Simscape 예제를 실행하고 지정한 변수의 시계열을 CSV로 쓴다.
%   example      예제 폴더 이름 (Documents/MATLAB/Examples/R2026a/simscape 아래).
%   model        모델 이름.
%   setup        실행 전에 기본 작업 공간에서 실행할 MATLAB 코드 ('' 가능).
%   signals      n x 3 셀: {블록 경로 (모델 이름 제외), 변수 이름, 단위}.
%   output_times 출력 시각 [s]. 풀이기가 이 시각을 지나도록 SpecifiedOutputTimes를 쓴다.
%   tolerance    [] 이면 원래 설정. 숫자이면 RelTol = AbsTol = tolerance, 최대 간격은 원래 값.
% 반환: 풀이기 이름과 실행 시간 [s].
examples = fullfile(getenv('USERPROFILE'), 'Documents', 'MATLAB', 'Examples', 'R2026a', 'simscape');
old = pwd;
cleanup = onCleanup(@() cd(old));
evalin('base', 'clear');
bdclose('all');
cd(fullfile(examples, example));
if ~isempty(setup)
    evalin('base', setup);
end
load_system(model);
options = {'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(output_times, 17), ...
    'ReturnWorkspaceOutputs', 'on'};
if ~isempty(tolerance)
    options = [options, {'RelTol', num2str(tolerance), 'AbsTol', num2str(tolerance)}];
end
tic;
out = sim(model, options{:});
info.elapsed_s = toc;
info.solver = get_param(model, 'CompiledSolverName');
simlog = out.get(get_param(model, 'SimscapeLogName'));
columns = zeros(numel(output_times), size(signals, 1));
for i = 1:size(signals, 1)
    node = simscape.logging.findNode(simlog, [model '/' signals{i, 1}]);
    series = node.(signals{i, 2}).series;
    time = series.time;
    values = series.values(signals{i, 3});
    for n = 1:numel(output_times)
        index = find(abs(time - output_times(n)) <= 1e-9 * max(1, abs(output_times(n))), 1, 'last');
        if isempty(index)
            error('reference:time', '%s.%s has no sample at t = %g', signals{i, 1}, signals{i, 2}, output_times(n));
        end
        columns(n, i) = values(index);
    end
end
fid = fopen(output_file, 'w');
header = strjoin(cellfun(@(path, name) sprintf('%s.%s', strrep(path, ',', ' '), name), signals(:, 1), signals(:, 2), ...
    'UniformOutput', false), ',');
fprintf(fid, 't,%s\n', header);
for n = 1:numel(output_times)
    fprintf(fid, '%.17g', output_times(n));
    fprintf(fid, ',%.17g', columns(n, :));
    fprintf(fid, '\n');
end
fclose(fid);
fprintf('%s: solver %s, %.3f s, %d log points\n', model, info.solver, info.elapsed_s, numel(time));
end
