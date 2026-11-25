function continuous_proto(reference_folder)
% 연속 접촉 튀는 공을 ode45, ode15s + Events로 풀어 h_max, w_max 오차와 시간을 잰다.
ref = readtable(fullfile(reference_folder, 'continuous_reference.csv'), 'TextType', 'string');
h_ref = ref.value(ref.kind == "apex"); w_ref = ref.value(ref.kind == "deepest");
h_ref = h_ref(2:10); w_ref = w_ref(1:10);
solvers = {@ode45, @ode15s}; names = {'ode45', 'ode15s'};
for s = 1:2
    fprintf('%-7s %-10s %10s %10s %8s %10s\n', names{s}, 'tol', 'h relerr', 'w relerr', 'calls', 'time_s');
    for m = 0:2:24
        tol = 10^(-(4 + m / 4));
        [h, w, calls] = run_contact(solvers{s}, tol, 30);
        if numel(h) < 10 || numel(w) < 10
            fprintf('%-7s %-10.3e  only %d h, %d w\n', names{s}, tol, numel(h), numel(w));
            continue
        end
        h = h(:); w = w(:); h_err = max(abs(h(2:10) - h_ref) ./ abs(h_ref));
        w_err = max(abs(w(1:10) - w_ref) ./ abs(w_ref));
        elapsed = batched_time(@() run_contact(solvers{s}, tol, 30));
        fprintf('%-7s %-10.3e %10.3e %10.3e %8d %10.4e\n', names{s}, tol, h_err, w_err, calls, elapsed);
    end
end
end

function [hmax, wmax, calls] = run_contact(solver, tol, end_time)
g = 9.81; beta = 0.002; k = 1e6; d = 500;
hmax = 10; wmax = []; calls = 0;
t0 = 0; y = [10; 0; 0]; mode = 0;
flight = @(t, s) [s(2); -g - beta * s(2) * abs(s(2)); -(k / d) * s(3)];
contact = @(t, s) [s(2); -g - k * s(1) - d * s(2); -s(2)];
while t0 < end_time
    if mode == 0
        f = flight; ev = @flight_events;
    else
        f = contact; ev = @contact_events;
    end
    opts = odeset('RelTol', tol, 'AbsTol', tol * 1e-3, 'Events', ev);
    sol = solver(f, [t0 end_time], y, opts);
    calls = calls + sol.stats.nfevals;
    ie = sol.ie; te = sol.xe; ye = sol.ye;
    for i = 1:numel(ie)
        if ie(i) == 2 && te(i) > t0 + 1e-9
            a = f(te(i), ye(:, i));
            if a(2) < 0
                hmax(end + 1) = ye(1, i); %#ok<AGROW>
            elseif mode == 1
                wmax(end + 1) = ye(3, i); %#ok<AGROW>
            end
        end
    end
    if isempty(ie) || ie(end) ~= 1
        break
    end
    t0 = te(end); y = ye(:, end); mode = 1 - mode;
    if mode == 0
        y(3) = -y(1);
    end
end
end

function [value, terminal, direction] = flight_events(~, s)
value = [s(1) + s(3); s(2)]; terminal = [1; 0]; direction = [-1; -1];
end

function [value, terminal, direction] = contact_events(~, s)
value = [-1e6 * s(1) - 500 * s(2); s(2)]; terminal = [1; 0]; direction = [-1; 0];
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
