function simscape_synchronizer_timing(output_file)
% 작업 046: Synchronizer와 Double-Sided Synchronizer 시험 모델 SY1~SY6, DS1~DS3 (simscape_synchronizer.m)의 Simscape 정확도와 시간을 잰다 (docs/timing-method.md).
% 사용: simscape_synchronizer_timing()            -> benchmarks/data/simscape_synchronizer_timing.csv
%       simscape_synchronizer_timing(output_file) -> 그 파일에
% 모델은 simscape_synchronizer.m의 같은 이름 모델이다 (모델만 만드는 호출).
% 풀이기: ode45, ode15s. RelTol = 10^(-(3 + m/4)), m = 4, 6, ..., 32. AbsTol = 1e-3 RelTol. MaxStep은 기본값(auto).
% 정확도: scd = -log10(최대 상대 오차). 출력마다 기록 301개의 최대 절대 오차를
%         기준해 최대 크기로 나누고 그중 최대를 쓴다. 기준해: benchmarks/data/synchronizer_reference_<이름>.csv
%         (부품 손 조립 회로망, DOPRI5 rtol 1e-13, prototypes/046-synchronizer/reference.jl).
% 시간: Fast Restart로 컴파일을 뺀 sim() 한 번의 벽시계 시간. 7번 재고 처음 2번을 버린 평균 [s].
% CSV 열: problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s (통계 열은 0).

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'simscape_synchronizer_timing.csv');
end
names = {'SY1', 'SY2', 'SY3', 'SY4', 'SY5', 'SY6', 'DS1', 'DS2', 'DS3'};
stop_s = 3;
record_count = 301;
times = linspace(0, stop_s, record_count);
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
for p = 1:numel(names)
    name = names{p};
    model = simscape_synchronizer([], name);
    reference = readmatrix(fullfile(data_folder, ['synchronizer_reference_' name '.csv']));
    set_param(model, 'StopTime', num2str(stop_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
        'OutputTimes', sprintf('linspace(0, %.17g, %d)', stop_s, record_count), ...
        'ExplicitSolverDiagnosticOptions', 'none');
    for solver = {'ode45', 'ode15s'}
        for m = 4:2:32
            rtol = 10^(-(3 + m / 4));
            atol = rtol * 1e-3;
            try
                [out, elapsed_s] = timed_sim(model, solver{1}, rtol, atol);
                values = out.yout;
                if size(values, 1) ~= record_count || any(abs(out.tout(:) - times(:)) > 1e-12 * stop_s)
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
                fprintf('%s %s %.1e: %s\n', name, solver{1}, rtol, exception.message);
                scd = NaN;
                elapsed_s = NaN;
                % 실패한 sim()은 Fast Restart를 켠 채로 남겨 다음 설정 변경과 close_system을 막는다.
                set_param(model, 'FastRestart', 'off');
            end
            fprintf(file_id, '%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', name, solver{1}, rtol, atol, scd, elapsed_s);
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
