function simscape_reference(output_csv, grid_sizes, building_sizes)
% 작업 013의 Simulink/Simscape 기준 시간과 정확도를 잰다.
% 모델: 균일 2D 열 격자(n x n), 건물(방 N개, 비례 제어), TwoMasses(정확도만).
% 풀이기: daessc와 ode15s. 허용 오차: RelTol = AbsTol = 1e-3 ... 1e-8 (AbsTol 단위 K).
% MaxStep = StopTime: 기본값(StopTime/50)이 느슨한 허용 오차에서 단계를 억지로 늘리지 않게 한다.
%
% 풀이기마다 두 번 컴파일한다.
% 1. 정확도: Simscape 로깅을 켜고 각 질량의 온도 T를 최종 시각에서 읽는다.
%    큰 모델에서 Simscape는 열저항의 열유량 등을 상태로 고르므로 최종 상태 벡터로는 온도를 읽을 수 없다.
%    scd = -log10(max_i |T_i - T_exact,i| / |T_exact,i - T_ambient|).
% 2. 시간: 로깅과 저장을 모두 끄고 Fast Restart로 첫 실행(컴파일 포함)을 한 뒤,
%    허용 오차마다 예비 실행 1번과 측정 3번의 중앙값을 쓴다.
%    run_s는 sim() 호출 전체의 벽시계 시간, execution_s는 SimulationMetadata의 순수 실행 시간이다.
% 첫 실행이 600 s보다 길거나 메모리가 부족하면 그 크기와 더 큰 크기는 재지 않고 한계 행을 남긴다.
% 건물 모델은 t = 600 s에서 비교한다: 가장 느린 시간 상수(약 400 s)의 과도 응답이 남아 있는 시각이다.
here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(output_csv)
    output_csv = fullfile(here, '..', 'data', 'simscape_013.csv');
end
if nargin < 2
    grid_sizes = [10, 20, 30, 50, 70, 100];
end
if nargin < 3
    building_sizes = [10, 20, 50, 100];
end
tolerances = 10 .^ -(3:8);
solvers = {'daessc', 'ode15s'};
compile_limit_s = 600;
file = fopen(output_csv, 'w');
fprintf(file, 'model,size,solver,tolerance,first_s,run_s,execution_s,scd\n');
cleanup = onCleanup(@() fclose(file));

if ~isempty(building_sizes)
    two_masses = simscape_two_masses();
    measure(file, two_masses, 'two_masses', 2, 1.0, @two_masses_scd, tolerances, solvers, compile_limit_s);
    close_system(two_masses, 0);
end

for N = building_sizes
    model = simscape_building(N);
    reached_limit = measure_or_limit(file, model, 'building', N, 600, @(out) building_scd(out, N), ...
        tolerances, solvers, compile_limit_s);
    close_system(model, 0);
    if reached_limit
        break
    end
end

for n = grid_sizes
    model = simscape_heat_grid(n);
    reached_limit = measure_or_limit(file, model, 'heat_grid', n * n, 0.1, @(out) grid_scd(out, n), ...
        tolerances, solvers, compile_limit_s);
    close_system(model, 0);
    if reached_limit
        break
    end
end
end

function reached_limit = measure_or_limit(file, model, label, model_size, stop_time, scd_function, tolerances, solvers, compile_limit_s)
% 컴파일 시간 한계와 메모리 부족을 한계 행으로 기록한다.
reached_limit = false;
try
    first_s = measure(file, model, label, model_size, stop_time, scd_function, tolerances, solvers, compile_limit_s);
    if first_s > compile_limit_s
        fprintf(file, '%s,%d,limit_time,0,%.3f,NaN,NaN,NaN\n', label, model_size, first_s);
        reached_limit = true;
    end
catch problem
    fprintf('%s %d failed: %s\n', label, model_size, problem.message);
    fprintf(file, '%s,%d,limit_error,0,NaN,NaN,NaN,NaN\n', label, model_size);
    try
        set_param(model, 'FastRestart', 'off');
    catch
    end
    reached_limit = true;
end
end

function worst_first_s = measure(file, model, label, model_size, stop_time, scd_function, tolerances, solvers, compile_limit_s)
% 한 모델을 모든 풀이기와 허용 오차로 실행하고 CSV에 한 줄씩 쓴다.
worst_first_s = 0;
common = {'StopTime', num2str(stop_time), 'MaxStep', num2str(stop_time), ...
    'SaveFinalState', 'off', 'SaveOutput', 'off', 'SaveTime', 'off', 'SaveState', 'off', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on'};
for s = 1:numel(solvers)
    % 1단계: 정확도 (로깅 켬).
    set_param(model, 'FastRestart', 'off');
    set_param(model, common{:}, 'Solver', solvers{s}, 'RelTol', num2str(tolerances(1)), ...
        'AbsTol', num2str(tolerances(1)), 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off', ...
        'FastRestart', 'on');
    start = tic;
    sim(model);
    logged_first_s = toc(start);
    fprintf('%s %d %s logged first=%.1f s\n', label, model_size, solvers{s}, logged_first_s);
    if logged_first_s > compile_limit_s
        worst_first_s = logged_first_s;
        set_param(model, 'FastRestart', 'off');
        return
    end
    scd = zeros(size(tolerances));
    for k = 1:numel(tolerances)
        set_param(model, 'RelTol', num2str(tolerances(k)), 'AbsTol', num2str(tolerances(k)));
        out = sim(model);
        scd(k) = scd_function(out);
    end
    % 2단계: 시간 (로깅 끔).
    set_param(model, 'FastRestart', 'off');
    set_param(model, 'SimscapeLogType', 'none', 'RelTol', num2str(tolerances(1)), ...
        'AbsTol', num2str(tolerances(1)), 'FastRestart', 'on');
    start = tic;
    sim(model);
    first_s = toc(start);
    worst_first_s = max(worst_first_s, first_s);
    fprintf('%s %d %s first=%.1f s\n', label, model_size, solvers{s}, first_s);
    for k = 1:numel(tolerances)
        set_param(model, 'RelTol', num2str(tolerances(k)), 'AbsTol', num2str(tolerances(k)));
        sim(model);
        times = zeros(1, 3);
        execution_times = zeros(1, 3);
        for repeat = 1:3
            start = tic;
            out = sim(model);
            times(repeat) = toc(start);
            execution_times(repeat) = out.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
        end
        fprintf(file, '%s,%d,%s,%.0e,%.3f,%.5f,%.5f,%.3f\n', label, model_size, solvers{s}, tolerances(k), ...
            first_s, median(times), median(execution_times), scd(k));
        fprintf('%s %d %s tol=%.0e run=%.4f s execution=%.4f s scd=%.2f\n', label, model_size, solvers{s}, ...
            tolerances(k), median(times), median(execution_times), scd(k));
    end
    set_param(model, 'FastRestart', 'off');
end
end

function value_K = final_temperature(out, block)
% Simscape 로그에서 Thermal Mass 블록의 온도 T [K]를 최종 시각에서 읽는다.
series = out.simlog.(block).T.series;
values_K = series.values('K');
value_K = values_K(end);
end

function scd = two_masses_scd(out)
% 정확한 해: T1,2 = 323.15 +- 50 exp(-4 t / 3), t = 1 s. 기준 온도는 평형 온도 323.15 K.
deviation = 50 * exp(-4 / 3);
first_error = abs(final_temperature(out, 'mass1') - (323.15 + deviation));
second_error = abs(final_temperature(out, 'mass2') - (323.15 - deviation));
scd = -log10(max(first_error, second_error) / deviation);
end

function scd = building_scd(out, N)
% 정확한 해: 선형 계 dT/dt = A T + b를 증강 행렬 지수로 t = 600 s까지 푼다.
capacity = 1e5;
r_wall = 0.01;
r_out = 0.02;
gain = 200;
outside_K = 273.15;
A = zeros(N);
b = zeros(N, 1);
initial = zeros(N, 1);
for i = 1:N
    initial(i) = 283.15 + 10 * (i - 1) / max(N - 1, 1);
    setpoint_K = 288.15 + 7 * mod(37 * i, N) / N;
    A(i, i) = -(1 / r_out + gain);
    b(i) = outside_K / r_out + gain * setpoint_K;
    if i > 1
        A(i, i) = A(i, i) - 1 / r_wall;
        A(i, i - 1) = 1 / r_wall;
    end
    if i < N
        A(i, i) = A(i, i) - 1 / r_wall;
        A(i, i + 1) = 1 / r_wall;
    end
end
propagator = expm([A, b; zeros(1, N + 1)] / capacity * 600);
exact = propagator(1:N, 1:N) * initial + propagator(1:N, end);
worst = 0;
for i = 1:N
    value_K = final_temperature(out, sprintf('Room_%d', i));
    worst = max(worst, abs(value_K - exact(i)) / abs(exact(i) - outside_K));
end
scd = -log10(worst);
end

function scd = grid_scd(out, n)
% 정확한 해: 300 + 100 sin(pi i h) sin(pi j h) exp(-lambda t), t = 0.1 s.
h = 1 / (n + 1);
lambda = (8 / h^2) * sin(pi * h / 2)^2;
worst = 0;
for j = 1:n
    for i = 1:n
        deviation = 100 * sin(pi * i * h) * sin(pi * j * h) * exp(-lambda * 0.1);
        value_K = final_temperature(out, sprintf('M_%d_%d', i, j));
        worst = max(worst, abs(value_K - 300 - deviation) / abs(deviation));
    end
end
scd = -log10(worst);
end
