function trial_timing(output_file)
% 054 시운전: Simscape 예제의 실행 시간과 정확도를 잰다.
% 풀이기: 예제의 원래 풀이기 (VariableStepAuto가 고른 것)와 ode15s. 둘이 같으면 하나만 잰다.
% 허용 오차: RelTol = AbsTol = 1e-3 (예제 원래 값)과 1e-6. 최대 간격은 예제 원래 값이다.
% 시간: Fast Restart로 컴파일을 뺀 sim의 ExecutionElapsedWallTime [s]. 7번 재고 처음 2번을 버린 평균.
% 출력 방식: grid = 기준해와 같은 출력 시각 지정 (Simulink가 그 시각마다 걸음을 자른다),
%   native = 예제 원래 방식 (RefineOutputTimes). native의 풀이기 이름 끝에 +native를 붙인다.
% 정확도: 따로 한 번 실행한 Simscape 로그를 정밀 기준해 (results/<이름>_ref.csv)와 비교한다.
%   native는 로그 (걸음 시각)를 기준 시각에 선형 보간한다.
%   err = 변수마다 max|y − y_ref| / (y_ref 범위)의 최댓값. Nuri가 같은 변수를 내는 열만 쓴다.
% CSV 열: problem,solver,tolerance,err,time_s
names = {'iron_rod_lumped', 'iron_rod_segmented', 'simple_mechanical', 'hard_stop', 'stick_slip', ...
    'msd_controller', 'rc_circuit', 'rc_cascaded', 'motor_thermal'};
tolerances = [1e-3, 1e-6];
here = fileparts(mfilename('fullpath'));
examples = fullfile(getenv('USERPROFILE'), 'Documents', 'MATLAB', 'Examples', 'R2026a', 'simscape');
fid = fopen(output_file, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'problem,solver,tolerance,err,time_s\n');
old = pwd;
for i = 1:numel(names)
    example = trial_example(names{i});
    evalin('base', 'clear');
    bdclose('all');
    cd(fullfile(examples, example.folder));
    if ~isempty(example.setup)
        evalin('base', example.setup);
    end
    model = example.model;
    load_system(model);
    reference = readmatrix(fullfile(here, 'results', sprintf('%s_ref.csv', names{i})));
    shipped = get_param(model, 'Solver');
    shipped_refine = get_param(model, 'Refine');
    solvers = {shipped, 'ode15s'};
    shipped_compiled = '';
    for tolerance = tolerances
        for s = 1:numel(solvers)
            if s == 2 && strcmp(shipped_compiled, 'ode15s')
                continue
            end
            for output_mode = {'grid', 'native'}
                set_param(model, 'FastRestart', 'off');
                set_param(model, 'Solver', solvers{s}, 'RelTol', num2str(tolerance), 'AbsTol', num2str(tolerance));
                if strcmp(output_mode{1}, 'grid')
                    set_param(model, 'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(example.times, 17));
                else
                    set_param(model, 'OutputOption', 'RefineOutputTimes', 'Refine', shipped_refine);
                end
                set_param(model, 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off');
                out = sim(model, 'ReturnWorkspaceOutputs', 'on');
                solver_name = get_param(model, 'CompiledSolverName');
                err = trial_error(out.get(get_param(model, 'SimscapeLogName')), model, example, reference);
                set_param(model, 'SimscapeLogType', 'none');
                set_param(model, 'FastRestart', 'on');
                sim(model);
                run_s = zeros(1, 7);
                for run = 1:7
                    out = sim(model, 'ReturnWorkspaceOutputs', 'on');
                    run_s(run) = out.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
                end
                set_param(model, 'FastRestart', 'off');
                label = solver_name;
                if strcmp(output_mode{1}, 'native')
                    label = [solver_name '+native'];
                end
                fprintf(fid, '%s,%s,%g,%.6g,%.6g\n', names{i}, label, tolerance, err, mean(run_s(3:7)));
                fprintf('%s %s %g: err %.3g, %.4g s\n', names{i}, label, tolerance, err, mean(run_s(3:7)));
            end
            if s == 1
                shipped_compiled = solver_name;
            end
        end
    end
    set_param(model, 'Solver', shipped);
    close_system(model, 0);
    cd(old);
end
end

function err = trial_error(simlog, model, example, reference)
% 정밀 기준해와의 최대 상대 오차 (변수 범위로 나눔). Nuri 열이 있는 변수만 쓴다.
err = 0;
for i = 1:size(example.signals, 1)
    if isempty(example.nuri_columns{i})
        continue
    end
    node = simscape.logging.findNode(simlog, [model '/' example.signals{i, 1}]);
    series = node.(example.signals{i, 2}).series;
    values = series.values(example.signals{i, 3});
    time = series.time;
    reference_values = reference(:, i + 1);
    % 기록 시각에서 기준 시각으로 선형 보간한다. 같은 시각이 여러 번 기록되면 마지막 값을 쓴다
    % (사건 뒤의 값). 출력 시각을 지정한 실행에서는 보간이 기록값을 그대로 돌려준다.
    [time, last] = unique(time, 'last');
    values = values(last);
    sampled = interp1(time, values, example.times(:), 'linear');
    range = max(reference_values) - min(reference_values);
    err = max(err, max(abs(sampled - reference_values)) / range);
end
end
