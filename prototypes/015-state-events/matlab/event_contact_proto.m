function event_contact_proto(reference_folder)
% 순간 충돌 튀는 공을 ode45, ode15s + Events (재시작 반복문)로 풀어 정확도와 시간을 잰다.
% 멈춤 규칙: 튐 직후 속도 < 1e-10 m/s이면 멈춘다 (Nuri 시제품과 같음).
linear_reference = readmatrix(fullfile(reference_folder, 'bounces_linear.csv'), 'OutputType', 'double');
drag_reference = readmatrix(fullfile(reference_folder, 'bounces_drag.csv'), 'OutputType', 'double');
cases = {{0, linear_reference(:, 2)}, {0.002, drag_reference(:, 2)}};
solvers = {@ode45, @ode15s};
names = {'ode45', 'ode15s'};
for c = 1:2
    drag = cases{c}{1}; reference = cases{c}{2};
    fprintf('== drag %.3f ==\n', drag);
    for s = 1:2
        fprintf('%-7s %-10s %12s %12s %6s %8s %10s\n', names{s}, 'tol', 'max|dt|100', 'last err', 'count', 'calls', 'time_s');
        for m = 0:2:24
            tol = 10^(-(4 + m / 4));
            [bounces, calls] = run_bounces(solvers{s}, drag, tol);
            n = min(100, numel(bounces));
            worst = max(abs(bounces(1:n) - reference(1:n)'));
            last_err = bounces(end) - reference(min(end, numel(bounces)));
            elapsed = batched_time(@() run_bounces(solvers{s}, drag, tol));
            fprintf('%-7s %-10.3e %12.3e %12.3e %6d %8d %10.4e\n', names{s}, tol, worst, last_err, numel(bounces), calls, elapsed);
        end
    end
end
end

function [bounces, calls] = run_bounces(solver, drag, tol)
g = 9.81; mu = 0.9; v_rest = 1e-10; end_time = 30;
f = @(t, y) [y(2); -g - drag * y(2) * abs(y(2))];
opts = odeset('RelTol', tol, 'AbsTol', tol, 'Events', @ground);
t0 = 0; y = [10; 0]; bounces = zeros(1, 0); calls = 0;
while t0 < end_time
    sol = solver(f, [t0 end_time], y, opts);
    calls = calls + sol.stats.nfevals;
    if isempty(sol.ie)
        break
    end
    te = sol.xe(end); ye = sol.ye(:, end);
    bounces(end + 1) = te; %#ok<AGROW>
    t0 = te; y = [0; -mu * ye(2)];
    if y(2) < v_rest
        break
    end
end
end

function [value, terminal, direction] = ground(~, y)
value = y(1); terminal = 1; direction = -1;
end

function elapsed_s = batched_time(solve)
solve();
single_timer = tic; solve(); single_s = toc(single_timer);
repeats = max(1, ceil(0.1 / single_s));
batch_s = zeros(1, 7);
for run = 1:7
    batch_timer = tic;
    for repeat = 1:repeats
        solve();
    end
    batch_s(run) = toc(batch_timer);
end
elapsed_s = mean(batch_s(3:7)) / repeats;
end
