function c21_pendulum(output_file)
% 작업 018: ARGESIM C21 줄 진자 (4절)를 MATLAB ode45, ode15s + Events (재시작 반복문)로 푼다.
% 사용: c21_pendulum()            -> benchmarks/data/c21_pendulum_matlab.csv
%       c21_pendulum(output_file) -> 번갈아 측정의 한 회차 (docs/timing-method.md)
%
% 문제 (Körner, Breitenecker, SNE 26(2), 2016, 식 (39)~(46); 기준해 benchmarks/data/c21_pendulum_events.csv)
%   m = 1.5 kg, k = 0.9 kg/s, l = 1 m, g = 9.81 m/s², φ(0) = π/4, φ̇(0) = 15 1/s, [0, 8 s].
%   흔들림 상태 [φ, ω]: φ̈ = (g/l) sin φ − (k/m) φ̇. 줄 힘 F = m (l ω² − g cos φ)가 아래로 0을 지나면 낙하.
%   낙하 상태 [x, ẋ, y, ẏ]: ẍ = −(k/m) ẋ, ÿ = −g − (k/m) ẏ. x² + y² − l²가 위로 0을 지나면 흔들림.
%   전환은 Modelica 해답(SNE 28(2), 2018)과 같다. 꼭대기 φ̇ = 0 (종료하지 않음)의 시각을 기록한다.
%   scd = -log10(F, S 시각과 꼭대기 5개 시각의 최대 절대 오차 [s]). atol = 1e-3 rtol.
% 허용 오차: rtol = 10^-(3 + m/4), m = 4, 6, ..., 32 (1e-4 ~ 1e-11, 15점).
% 시간 (docs/timing-method.md 1단계): 0.1 s 이상으로 묶어 7번 재고, 처음 2번을 버린 평균 / 묶음 크기 [s].

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'c21_pendulum_matlab.csv');
end
reference_file = fullfile(data_folder, 'c21_pendulum_events.csv');
options = delimitedTextImportOptions('NumVariables', 8, 'VariableNamesLine', 1, 'DataLines', [2 Inf], ...
    'Delimiter', ',', 'VariableNames', {'kind', 'time_s', 'v1', 'v2', 'v3', 'v4', 'v5', 'v6'}, ...
    'VariableTypes', {'string', 'double', 'double', 'double', 'double', 'double', 'double', 'double'});
reference = readtable(reference_file, options);
f_time = reference.time_s(find(reference.kind == "F", 1));
s_time = reference.time_s(find(reference.kind == "S", 1));
apex_times = reference.time_s(reference.kind == "apex");
apex_times = apex_times(apex_times < 8);
reference_times = [f_time; s_time; apex_times];

file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
solvers = {@ode45, @ode15s};
names = {'ode45', 'ode15s'};
for s = 1:2
    for m = 4:2:32
        rtol = 10^(-(3 + m / 4));
        atol = 1e-3 * rtol;
        [times, calls] = run_pendulum(solvers{s}, rtol, atol);
        if numel(times) ~= numel(reference_times)
            scd = NaN;
        else
            scd = -log10(max(abs(times - reference_times)));
        end
        elapsed_s = batched_time(@() run_pendulum(solvers{s}, rtol, atol));
        fprintf(file_id, 'pendulum,%s,%.6e,%.6e,%.4f,0,0,%d,%.6e\n', names{s}, rtol, atol, scd, calls, elapsed_s);
    end
end
fclose(file_id);
end

function [times, calls] = run_pendulum(solver, rtol, atol)
m = 1.5; k = 0.9; l = 1.0; g = 9.81;
rate = k / m;
t_end = 8.0;
t = 0;
swing_state = [pi / 4; 15];
falling = false;
f_times = [];
s_times = [];
apex = [];
calls = 0;
swing_options = odeset('RelTol', rtol, 'AbsTol', atol, 'Events', @(~, z) swing_events(z, m, l, g));
fall_options = odeset('RelTol', rtol, 'AbsTol', atol, 'Events', @(~, z) fall_events(z, l));
while t < t_end
    if ~falling
        sol = solver(@(~, z) [z(2); g / l * sin(z(1)) - rate * z(2)], [t t_end], swing_state, swing_options);
        calls = calls + sol.stats.nfevals;
        % 꼭대기(2번 사건)는 기록만 한다. 1번 사건(F)에서 멈춘다.
        apex = [apex; sol.xe(sol.ie == 2)']; %#ok<AGROW>
        if isempty(sol.ie) || ~any(sol.ie == 1)
            break;
        end
        index = find(sol.ie == 1, 1);
        t = sol.xe(index);
        z = sol.ye(:, index);
        f_times(end + 1) = t; %#ok<AGROW>
        fall_state = [l * sin(z(1)); l * z(2) * cos(z(1)); l * cos(z(1)); -l * z(2) * sin(z(1))];
        previous_angle = z(1);
        falling = true;
    else
        sol = solver(@(~, w) [w(2); -rate * w(2); w(4); -g - rate * w(4)], [t t_end], fall_state, fall_options);
        calls = calls + sol.stats.nfevals;
        if isempty(sol.ie)
            break;
        end
        t = sol.xe(end);
        w = sol.ye(:, end);
        s_times(end + 1) = t; %#ok<AGROW>
        angle = atan2(w(1), w(3));
        angle = angle + 2 * pi * round((previous_angle - angle) / (2 * pi));
        swing_state = [angle; (w(3) * w(2) - w(1) * w(4)) / l^2];
        falling = false;
    end
end
times = [f_times(1:min(1, end))'; s_times(1:min(1, end))'; apex];
end

function [value, terminal, direction] = swing_events(z, m, l, g)
value = [m * (l * z(2)^2 - g * cos(z(1))); z(2)];
terminal = [1; 0];
direction = [-1; 0];
end

function [value, terminal, direction] = fall_events(w, l)
value = w(1)^2 + w(3)^2 - l^2;
terminal = 1;
direction = 1;
end

function elapsed_s = batched_time(solve)
samples = zeros(1, 7);
for i = 1:7
    repeats = 0;
    start = tic;
    while true
        solve();
        repeats = repeats + 1;
        elapsed = toc(start);
        if elapsed >= 0.1
            break;
        end
    end
    samples(i) = elapsed / repeats;
end
elapsed_s = mean(samples(3:7));
end
