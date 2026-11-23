% 큰 강성 문제 MEDAKZO와 2D 열전도를 MATLAB ode15s(희소 설정 JPattern)로 풀어 비교 기준을 만든다.
% MEDAKZO 출처: Test Set for IVP Solvers release 2.4, src/problems/medakzo.f, report/medakzo.pdf.
% 결과는 benchmarks/data/ode15s_large_problems.csv에 쓴다.
%
% MEDAKZO의 scd는 문서의 규약대로 절대 오차다 (일부 성분이 0이기 때문이다).
%   scd   = -log10( max_i |y_i - yref_i| ),  i = 79, 80, 133, 134, 171, 172, 199, 200
% 2D 열전도의 scd는 모든 성분의 상대 오차다.
%   scd   = -log10( max_i |y_i - yexact_i| / |yexact_i| )
% mescd = -log10( max_i |y_i - yref_i| / (atol/rtol + |yref_i|) )
% 시간은 timeit의 중앙값 [s]이다. 출력 1개를 명시해 그래프 창이 열리지 않게 한다.

script_folder = fileparts(mfilename('fullpath'));
output_file = fullfile(script_folder, '..', 'data', 'ode15s_large_problems.csv');
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,size,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s\n');

% ---- MEDAKZO: neqn = 400, t in [0, 20], phi가 t = 5에서 2에서 0으로 바뀐다.
% 불연속을 정확히 다루기 위해 [0, 5]와 [5, 20]을 차례로 푼다.
neqn = 400;
y0 = zeros(neqn, 1);
y0(2:2:end) = 1;
indices = [79, 80, 133, 134, 171, 172, 199, 200];
yref = [0.2339942217046434e-003; -0.1127916494884468e-141; 0.3576835958481664e-003; ...
        0.5931668289615909e-108; 0.3085949832350532e-003; 0.6193143746524996e-046; ...
        0.1173741304462833e-003; 0.6190822732534586e-005];
pattern = spdiags(ones(neqn, 5), -2:2, neqn, neqn);
for m = 0:40
    rtol = 10^(-(4 + m / 8));
    atol = rtol;
    options = odeset('RelTol', rtol, 'AbsTol', atol, 'JPattern', pattern);
    run = @() medakzo_two_segments(y0, options);
    [y_end, stats] = run();
    error_abs = abs(y_end(indices) - yref);
    scd = -log10(max(error_abs));
    mescd = -log10(max(error_abs ./ (atol / rtol + abs(yref))));
    elapsed_s = timeit(run, 1);
    fprintf(file_id, 'medakzo,400,ndf,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n', ...
        rtol, atol, scd, mescd, stats(1), stats(2), stats(3), stats(4), stats(5), stats(6), elapsed_s);
end

% ---- 2D 열전도: 단위 정사각형, 경계 온도 0, 내부 n x n 격자, 5점 차분.
% 초기값 sin(pi x) sin(pi y)는 이산 라플라시안의 고유벡터이므로 정확한 해가 있다.
%   u(t) = u0 exp(-lambda t),  lambda = (8 / h^2) sin^2(pi h / 2),  h = 1 / (n + 1)
t_end = 0.1;
for n = [10, 20, 30, 50, 70, 100]
    h = 1 / (n + 1);
    grid_1d = (1:n)' * h;
    [x_grid, y_grid] = ndgrid(grid_1d, grid_1d);
    u0 = sin(pi * x_grid(:)) .* sin(pi * y_grid(:));
    lambda = (8 / h^2) * sin(pi * h / 2)^2;
    exact = u0 * exp(-lambda * t_end);
    one_d = spdiags(ones(n, 1) * [1, -2, 1], -1:1, n, n) / h^2;
    laplacian = kron(speye(n), one_d) + kron(one_d, speye(n));
    rhs = @(t, u) laplacian * u;
    pattern = spones(laplacian);
    for m = 0:8
        rtol = 10^(-(4 + m / 2));
        atol = rtol;
        options = odeset('RelTol', rtol, 'AbsTol', atol, 'JPattern', pattern);
        solution = ode15s(rhs, [0, t_end], u0, options);
        u_end = solution.y(:, end);
        error_abs = abs(u_end - exact);
        scd = -log10(max(error_abs ./ abs(exact)));
        mescd = -log10(max(error_abs ./ (atol / rtol + abs(exact))));
        elapsed_s = timeit(@() ode15s(rhs, [0, t_end], u0, options), 1);
        s = solution.stats;
        fprintf(file_id, 'heat2d,%d,ndf,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n', ...
            n * n, rtol, atol, scd, mescd, s.nsteps, s.nfailed, s.nfevals, s.npds, s.ndecomps, s.nsolves, elapsed_s);
    end
end
fclose(file_id);

info_file = fullfile(script_folder, '..', 'data', 'ode15s_large_problems_info.txt');
info_id = fopen(info_file, 'w');
fprintf(info_id, 'MATLAB version: %s\n', version);
fprintf(info_id, 'Computer: %s\n', computer);
fprintf(info_id, 'Date: %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
fprintf(info_id, 'Timing: timeit median, one output requested; JPattern given, numerical Jacobian\n');
fclose(info_id);
fprintf('MATLAB %s, wrote %s\n', version, output_file);

function [y_end, stats] = medakzo_two_segments(y0, options)
    first = ode15s(@(t, y) medakzo_rhs(t, y), [0, 5], y0, options);
    second = ode15s(@(t, y) medakzo_rhs(t, y), [5, 20], first.y(:, end), options);
    y_end = second.y(:, end);
    a = first.stats;
    b = second.stats;
    stats = [a.nsteps + b.nsteps, a.nfailed + b.nfailed, a.nfevals + b.nfevals, ...
             a.npds + b.npds, a.ndecomps + b.ndecomps, a.nsolves + b.nsolves];
end

function f = medakzo_rhs(t, y)
    % src/problems/medakzo.f의 feval을 그대로 옮긴 것이다.
    neqn = numel(y);
    N = neqn / 2;
    k = 100;
    c = 4;
    dzeta = 1 / N;
    dzeta2 = dzeta * dzeta;
    dum = (dzeta - 1) * (dzeta - 1) / c;
    alpha = 2 * (dzeta - 1) * dum / c;
    beta = dum * dum;
    if t <= 5
        phi = 2;
    else
        phi = 0;
    end
    f = zeros(neqn, 1);
    f(1) = (phi - 2 * y(1) + y(3)) * beta / dzeta2 + alpha * (y(3) - phi) / (2 * dzeta) - k * y(1) * y(2);
    f(2) = -k * y(1) * y(2);
    for j = 2:N-1
        i = 2 * j - 1;
        zeta = j * dzeta;
        dum = (zeta - 1) * (zeta - 1) / c;
        alpha = 2 * (zeta - 1) * dum / c;
        beta = dum * dum;
        f(i) = (y(i - 2) - 2 * y(i) + y(i + 2)) * beta / dzeta2 + alpha * (y(i + 2) - y(i - 2)) / (2 * dzeta) - k * y(i) * y(i + 1);
        i = 2 * j;
        f(i) = -k * y(i) * y(i - 1);
    end
    f(2 * N - 1) = -k * y(2 * N - 1) * y(2 * N);
    f(2 * N) = -k * y(2 * N - 1) * y(2 * N);
end
