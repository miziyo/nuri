function ode45_nonstiff(output_file)
% 작업 014의 비강성 시험 문제를 MATLAB ode45로 풀어 비교 기준을 만든다.
% 사용: ode45_nonstiff()            -> benchmarks/data/ode45_nonstiff.csv
%       ode45_nonstiff(output_file) -> 번갈아 측정의 한 회차 (docs/timing-method.md)
%
% 문제
%   kepler_e* : 이체 문제 (케플러 궤도), 이심률 e = 0.1, 0.3, 0.5, 0.7, 0.9, t in [0, 20].
%               x(0) = 1 - e, y(0) = 0, x'(0) = 0, y'(0) = sqrt((1 + e)/(1 - e)).
%               정확한 해: 케플러 방정식 E - e sin(E) = t를 Newton으로 푼다.
%   arenstorf : 제한 삼체 문제의 주기 궤도 (Hairer, Norsett, Wanner, Solving ODEs I, 2nd ed., 1993, II.0).
%               mu = 0.012277471, 주기 T = 17.0652165601579625588917206249, 정확한 해 y(T) = y(0).
%   pleiades  : IVP Test Set release 2.4 (Mazzia, Magherini), report/plei.pdf, t in [0, 3].
%               기준해: plei.pdf Table II.6.2.
%
% 정확도
%   kepler, arenstorf: scd = -log10( max(|x - x_ref|, |y - y_ref|) )  (위치 성분의 절대 오차, 크기 약 1)
%   pleiades:          scd = -log10( max_{i<=14} |y_i - yref_i| / |yref_i| )  (문서의 규약)
% 시간 (docs/timing-method.md 1단계)
%   한 번의 풀이가 0.1 s보다 짧으면 묶어서 0.1 s 이상으로 만든다.
%   묶음을 7번 재고 처음 2번을 버린 뒤 5번의 평균을 묶음 크기로 나눈다 [s].

if nargin < 1
    script_folder = fileparts(mfilename('fullpath'));
    output_file = fullfile(script_folder, '..', 'data', 'ode45_nonstiff.csv');
end

problems = {};
eccentricities = [0.1, 0.3, 0.5, 0.7, 0.9];
for e = eccentricities
    problems{end + 1} = struct( ...
        'name', sprintf('kepler_e%d', round(10 * e)), ...
        'rhs', @kepler_rhs, ...
        'y0', [1 - e; 0; 0; sqrt((1 + e) / (1 - e))], ...
        'tend', 20.0, ...
        'yref', kepler_exact(e, 20.0), ...
        'relative', false);
end

arenstorf_period = 17.0652165601579625588917206249;
arenstorf_y0 = [0.994; 0; 0; -2.00158510637908252240537862224];
problems{end + 1} = struct( ...
    'name', 'arenstorf', ...
    'rhs', @arenstorf_rhs, ...
    'y0', arenstorf_y0, ...
    'tend', arenstorf_period, ...
    'yref', arenstorf_y0(1:2), ...
    'relative', false);

problems{end + 1} = struct( ...
    'name', 'pleiades', ...
    'rhs', @pleiades_rhs, ...
    'y0', [3; 3; -1; -3; 2; -2; 2; 3; -3; 2; 0; 0; -4; 4; ...
           0; 0; 0; 0; 0; 1.75; -1.5; 0; 0; 0; -1.25; 1; 0; 0], ...
    'tend', 3.0, ...
    'yref', [0.3706139143970502; 0.3237284092057233e1; -0.3222559032418324e1; ...
             0.6597091455775310; 0.3425581707156584; 0.1562172101400631e1; ...
             -0.7003092922212495; -0.3943437585517392e1; -0.3271380973972550e1; ...
             0.5225081843456543e1; -0.2590612434977470e1; 0.1198213693392275e1; ...
             -0.2429682344935824; 0.1091449240428980e1], ...
    'relative', true);

file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
for p = 1:numel(problems)
    problem = problems{p};
    for m = 0:2:24
        rtol = 10^(-(4 + m / 4));
        atol = rtol;
        options = odeset('RelTol', rtol, 'AbsTol', atol);
        solution = ode45(problem.rhs, [0, problem.tend], problem.y0, options);
        y_end = solution.y(:, end);
        compared = numel(problem.yref);
        error_values = abs(y_end(1:compared) - problem.yref);
        if problem.relative
            error_values = error_values ./ abs(problem.yref);
        end
        scd = -log10(max(error_values));
        elapsed_s = batched_time(@() ode45(problem.rhs, [0, problem.tend], problem.y0, options));
        stats = solution.stats;
        fprintf(file_id, '%s,ode45,%.6e,%.6e,%.4f,%d,%d,%d,%.6e\n', problem.name, rtol, atol, ...
            scd, stats.nsteps, stats.nfailed, stats.nfevals, elapsed_s);
    end
end
fclose(file_id);
end

function elapsed_s = batched_time(solve)
% 출력 1개를 받는다. 출력이 없으면 ode45가 그래프 창(odeplot)을 연다.
solution = solve(); %#ok<NASGU>
single_timer = tic;
solution = solve(); %#ok<NASGU>
single_s = toc(single_timer);
repeats = max(1, ceil(0.1 / single_s));
batch_s = zeros(1, 7);
for run = 1:7
    batch_timer = tic;
    for repeat = 1:repeats
        solution = solve(); %#ok<NASGU>
    end
    batch_s(run) = toc(batch_timer);
end
elapsed_s = mean(batch_s(3:7)) / repeats;
end

function dy = kepler_rhs(~, y)
r3 = (y(1)^2 + y(2)^2)^1.5;
dy = [y(3); y(4); -y(1) / r3; -y(2) / r3];
end

function position = kepler_exact(e, t)
% 근점에서 출발한 반지름 1 궤도: 평균 근점 이각 M = t, E - e sin(E) = M.
E = t;
for iteration = 1:50
    E = E - (E - e * sin(E) - t) / (1 - e * cos(E));
end
position = [cos(E) - e; sqrt(1 - e^2) * sin(E)];
end

function dy = arenstorf_rhs(~, y)
mu = 0.012277471;
mu_prime = 1 - mu;
d1 = ((y(1) + mu)^2 + y(2)^2)^1.5;
d2 = ((y(1) - mu_prime)^2 + y(2)^2)^1.5;
dy = [y(3); y(4); ...
      y(1) + 2 * y(4) - mu_prime * (y(1) + mu) / d1 - mu * (y(1) - mu_prime) / d2; ...
      y(2) - 2 * y(3) - mu_prime * y(2) / d1 - mu * y(2) / d2];
end

function dz = pleiades_rhs(~, z)
x = z(1:7);
y = z(8:14);
fx = zeros(7, 1);
fy = zeros(7, 1);
for i = 1:7
    for j = 1:7
        if j ~= i
            r = (x(i) - x(j))^2 + (y(i) - y(j))^2;
            r32 = r * sqrt(r);
            fx(i) = fx(i) + j * (x(j) - x(i)) / r32;
            fy(i) = fy(i) + j * (y(j) - y(i)) / r32;
        end
    end
end
dz = [z(15:28); fx; fy];
end
