function simscape_gears_backlash_timing(output_file)
% 작업 051b: 백래시 Simple Gear 시험 모델 10개 (simscape_gears_backlash.m)의 Simscape 정확도와 시간을 잰다 (docs/timing-method.md).
% 사용: simscape_gears_backlash_timing()            -> benchmarks/data/simscape_gears_backlash_timing.csv
%       simscape_gears_backlash_timing(output_file) -> 그 파일에
% 모델은 simscape_gears_backlash.m의 같은 이름 모델이다 (모델만 만드는 호출).
% BL5, BL8은 Simscape 결함 (prototypes/051b-gears/notes.md 10, 14절) 때문에 Simscape가 물리 기준해에 수렴하지 않는다.
% 그래서 Simscape 자신의 식을 푼 기준해로 정확도를 잰다 (같은 정확도의 풀이 비용을 비교하려는 것이다):
%   BL5: gears_backlash_simscape_model_BL5.csv (결함 재현판, Simscape와 1.0e-9)
%   BL8: gears_backlash_simscape_model_BL8.csv (Simscape 충격량 비 재생판, Simscape와 3.4e-9)
% 풀이기: ode45, ode15s. RelTol = 10^(-(3 + m/4)), m = 4, 6, ..., 32. AbsTol = 1e-3 RelTol. MaxStep은 기본값(auto).
% 정확도: scd = -log10(최대 상대 오차). 출력마다 기록 201개의 최대 절대 오차를
%         기준해 최대 크기로 나누고 그중 최대를 쓴다. 기준해: benchmarks/data/gears_backlash_reference_<이름>.csv (독립 ODE, prototypes/051b-gears/reference.jl).
% 시간: Fast Restart로 컴파일을 뺀 sim() 한 번의 벽시계 시간. 7번 재고 처음 2번을 버린 평균 [s].
% CSV 열: problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s (통계 열은 0).

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'simscape_gears_backlash_timing.csv');
end
names = {'BL1', 'BL2', 'BL3', 'BL4', 'BL5', 'BL6', 'BL7', 'BL8', 'BL9', 'BL10'};
problems = cell(numel(names), 1);
for k = 1:numel(names)
    problems{k} = struct('name', names{k}, 'build', @() simscape_gears_backlash([], names{k}), 'stop_s', 4);
end
record_count = 201;
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
for p = 1:numel(problems)
    problem = problems{p};
    model = problem.build();
    if any(strcmp(problem.name, {'BL5', 'BL8'}))
        reference = readmatrix(fullfile(data_folder, ['gears_backlash_simscape_model_' problem.name '.csv']));
    else
        reference = readmatrix(fullfile(data_folder, ['gears_backlash_reference_' problem.name '.csv']));
    end
    times = linspace(0, problem.stop_s, record_count);
    set_param(model, 'StopTime', num2str(problem.stop_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
        'OutputTimes', sprintf('linspace(0, %.17g, %d)', problem.stop_s, record_count), ...
        'ExplicitSolverDiagnosticOptions', 'none', 'SaveFormat', 'Array');
    for solver = {'ode45', 'ode15s'}
        for m = 4:2:32
            rtol = 10^(-(3 + m / 4));
            atol = rtol * 1e-3;
            try
                [out, elapsed_s] = timed_sim(model, solver{1}, rtol, atol);
                values = out.yout;
                if size(values, 1) ~= record_count || any(abs(out.tout(:) - times(:)) > 1e-12 * problem.stop_s)
                    scd = NaN;
                else
                    worst = 0;
                    for column = 1:size(values, 2)
                        scale = max(abs(reference(:, column + 1)));
                        if scale == 0
                            scale = 1;   % 늘 0인 출력은 절대 오차를 쓴다.
                        end
                        error = max(abs(values(:, column) - reference(:, column + 1)));
                        worst = max(worst, error / scale);
                    end
                    scd = -log10(worst);
                end
            catch exception
                fprintf('%s %s %.1e: %s\n', problem.name, solver{1}, rtol, exception.message);
                scd = NaN;
                elapsed_s = NaN;
                % 실패한 sim()은 Fast Restart를 켠 채로 남겨 다음 설정 변경과 close_system을 막는다.
                set_param(model, 'FastRestart', 'off');
            end
            fprintf(file_id, '%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', problem.name, solver{1}, rtol, atol, scd, elapsed_s);
        end
    end
    close_system(model, 0);
end
fclose(file_id);
end

function [out, elapsed_s] = timed_sim(model, solver, rtol, atol)
set_param(model, 'FastRestart', 'off');
set_param(model, 'Solver', solver, 'RelTol', num2str(rtol), 'AbsTol', num2str(atol), 'FastRestart', 'on');
out = sim(model);
run_s = zeros(1, 7);
for run = 1:7
    timer = tic;
    sim(model);
    run_s(run) = toc(timer);
end
elapsed_s = mean(run_s(3:7));
set_param(model, 'FastRestart', 'off');
end
