% IVP Test Set의 VDPOL, ROBER, HIRES를 MATLAB ode15s로 풀어 비교 기준을 만든다.
% 출처: Test Set for IVP Solvers release 2.4 (Mazzia, Magherini), src/problems/*.f와 report/*.pdf.
% 결과는 benchmarks/data/ode15s_ivp_testset.csv에 쓴다.
%
% scd   = -log10( max_i |y_i - yref_i| / |yref_i| )
% mescd = -log10( max_i |y_i - yref_i| / (atol/rtol + |yref_i|) )
% 시간은 timeit의 중앙값 [s]이다.

script_folder = fileparts(mfilename('fullpath'));
output_file = fullfile(script_folder, '..', 'data', 'ode15s_ivp_testset.csv');

problems = {};

% VDPOL: 크기 조정한 식, epsilon = 1e-6, t in [0, 2], atol = rtol.
problems{end + 1} = struct( ...
    'name', 'vdpol', ...
    'rhs', @(t, y) [y(2); ((1 - y(1)^2) * y(2) - y(1)) / 1.0e-6], ...
    'y0', [2; 0], ...
    'tend', 2.0, ...
    'yref', [0.1706167732170483e+01; -0.8928097010247975e+00], ...
    'm', 0:24, ...
    'rtol_exponent_offset', 4, ...
    'atol_factor', 1.0);

% ROBER: t in [0, 1e11], atol = 1e-4 rtol.
problems{end + 1} = struct( ...
    'name', 'rober', ...
    'rhs', @(t, y) [-0.04 * y(1) + 1e4 * y(2) * y(3); ...
                     0.04 * y(1) - 1e4 * y(2) * y(3) - 3e7 * y(2)^2; ...
                     3e7 * y(2)^2], ...
    'y0', [1; 0; 0], ...
    'tend', 1e11, ...
    'yref', [0.2083340149701255e-07; 0.8333360770334713e-13; 0.9999999791665050e+00], ...
    'm', 0:24, ...
    'rtol_exponent_offset', 4, ...
    'atol_factor', 1e-4);

% HIRES: t in [0, 321.8122], atol = rtol, rtol = 10^-(5 + m/4).
problems{end + 1} = struct( ...
    'name', 'hires', ...
    'rhs', @hires_rhs, ...
    'y0', [1; 0; 0; 0; 0; 0; 0; 0.0057], ...
    'tend', 321.8122, ...
    'yref', [0.7371312573325668e-3; 0.1442485726316185e-3; 0.5888729740967575e-4; ...
             0.1175651343283149e-2; 0.2386356198831331e-2; 0.6238968252742796e-2; ...
             0.2849998395185769e-2; 0.2850001604814231e-2], ...
    'm', 0:20, ...
    'rtol_exponent_offset', 5, ...
    'atol_factor', 1.0);

variants = {'ndf', 'bdf'};

file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s\n');
for p = 1:numel(problems)
    problem = problems{p};
    for v = 1:numel(variants)
        variant = variants{v};
        for m = problem.m
            rtol = 10^(-(problem.rtol_exponent_offset + m / 4));
            atol = problem.atol_factor * rtol;
            options = odeset('RelTol', rtol, 'AbsTol', atol);
            if strcmp(variant, 'bdf')
                options = odeset(options, 'BDF', 'on');
            end
            solution = ode15s(problem.rhs, [0, problem.tend], problem.y0, options);
            y_end = solution.y(:, end);
            absolute_error = abs(y_end - problem.yref);
            scd = -log10(max(absolute_error ./ abs(problem.yref)));
            mescd = -log10(max(absolute_error ./ (atol / rtol + abs(problem.yref))));
            % 출력 1개를 명시한다. 출력이 없으면 ode15s가 그래프 창(odeplot)을 열어 시간이 늘어난다.
            elapsed_s = timeit(@() ode15s(problem.rhs, [0, problem.tend], problem.y0, options), 1);
            stats = solution.stats;
            fprintf(file_id, '%s,%s,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n', ...
                problem.name, variant, rtol, atol, scd, mescd, stats.nsteps, stats.nfailed, ...
                stats.nfevals, stats.npds, stats.ndecomps, stats.nsolves, elapsed_s);
        end
    end
end
fclose(file_id);

% 측정 환경을 같은 폴더의 별도 파일에 남긴다.
info_file = fullfile(script_folder, '..', 'data', 'ode15s_ivp_testset_info.txt');
info_id = fopen(info_file, 'w');
fprintf(info_id, 'MATLAB version: %s\n', version);
fprintf(info_id, 'Computer: %s\n', computer);
fprintf(info_id, 'Date: %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
fprintf(info_id, 'Timing: timeit median, one output requested\n');
fclose(info_id);
fprintf('MATLAB %s, wrote %s\n', version, output_file);

function dydt = hires_rhs(~, y)
    % HIRES 식은 src/problems/hires.f의 feval을 그대로 옮긴 것이다.
    dydt = zeros(8, 1);
    dydt(1) = -1.71 * y(1) + 0.43 * y(2) + 8.32 * y(3) + 0.0007;
    dydt(2) = 1.71 * y(1) - 8.75 * y(2);
    dydt(3) = -10.03 * y(3) + 0.43 * y(4) + 0.035 * y(5);
    dydt(4) = 8.32 * y(2) + 1.71 * y(3) - 1.12 * y(4);
    dydt(5) = -1.745 * y(5) + 0.43 * (y(6) + y(7));
    dydt(6) = -280 * y(6) * y(8) + 0.69 * y(4) + 1.71 * y(5) - 0.43 * y(6) + 0.69 * y(7);
    dydt(7) = 280 * y(6) * y(8) - 1.81 * y(7);
    dydt(8) = -dydt(7);
end
