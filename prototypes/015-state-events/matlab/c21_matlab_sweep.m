function c21_matlab_sweep(reference_folder, output_file)
% 허용 오차: rtol = 10^-(3 + m/4), m = 0, 2, …, 36 (1e-3 ~ 1e-12, 19점).
% C21 튀는 공 두 문제를 MATLAB ode45, ode15s + Events (재시작 반복문)와
% Simulink ode45, ode15s (Fast Restart)로 풀어 Nuri와 같은 형식의 CSV를 쓴다.
%   bounce_drag: 순간 충돌, 공기 저항 0.002, [0, 30 s], 멈춤 속도 1e-10 m/s (Simulink는 자체 포화).
%                scd = -log10(첫 30번 튐 시각의 최대 오차 [s]). atol = rtol.
%   contact:     연속 접촉, [0, 4.5 s]. scd = -log10(max(h_max(2..10), w_max(1..10)의 최대 상대 오차)).
%                atol = 1e-3 rtol.
% 시간: MATLAB은 묶음 7번, 처음 2번을 버린 평균. Simulink는 Fast Restart sim() 7번, 처음 2번을 버린 평균.
drag_reference = readmatrix(fullfile(reference_folder, 'bounces_drag.csv'));
drag_reference = drag_reference(:, 2);
ref = readtable(fullfile(reference_folder, 'continuous_reference.csv'), 'TextType', 'string');
h_ref = ref.value(ref.kind == "apex"); w_ref = ref.value(ref.kind == "deepest");
h_ref = h_ref(2:10); w_ref = w_ref(1:10);
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
solvers = {@ode45, @ode15s}; names = {'ode45', 'ode15s'};
for s = 1:2
    for m = 0:2:36
        tol = 10^(-(3 + m / 4));
        [bounces, calls] = run_bounces(solvers{s}, tol);
        if numel(bounces) < 30
            scd = NaN;
        else
            scd = -log10(max(abs(bounces(1:30)' - drag_reference(1:30))));
        end
        elapsed = batched_time(@() run_bounces(solvers{s}, tol));
        fprintf(file_id, 'bounce_drag,%s,%.6e,%.6e,%.4f,0,0,%d,%.6e\n', names{s}, tol, tol, scd, calls, elapsed);
        [h, w, calls] = run_contact(solvers{s}, tol, 4.5);
        if numel(h) < 10 || numel(w) < 10
            scd = NaN;
        else
            scd = -log10(max([abs(h(2:10) - h_ref) ./ abs(h_ref); abs(w(1:10) - w_ref) ./ abs(w_ref)]));
        end
        elapsed = batched_time(@() run_contact(solvers{s}, tol, 4.5));
        fprintf(file_id, 'contact,%s,%.6e,%.6e,%.4f,0,0,%d,%.6e\n', names{s}, tol, tol * 1e-3, scd, calls, elapsed);
    end
end
bounce_model = 'c21_bounce';
contact_model = c21_contact_model();
set_param(contact_model, 'StopTime', '4.5');
build_bounce(bounce_model);
for solver = {'ode45', 'ode15s'}
    for m = 0:2:36
        tol = 10^(-(3 + m / 4));
        [bounces, elapsed] = simulink_run(bounce_model, solver{1}, tol, tol);
        t = bounces;
        if numel(t) < 30
            scd = NaN;
        else
            scd = -log10(max(abs(t(1:30) - drag_reference(1:30))));
        end
        fprintf(file_id, 'bounce_drag,simulink_%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', solver{1}, tol, tol, scd, elapsed);
        [out, elapsed] = simulink_sim(contact_model, solver{1}, tol, tol * 1e-3);
        [h, w] = contact_extrema(out);
        if numel(h) < 10 || numel(w) < 10
            scd = NaN;
        else
            scd = -log10(max([abs(h(2:10) - h_ref) ./ abs(h_ref); abs(w(1:10) - w_ref) ./ abs(w_ref)]));
        end
        fprintf(file_id, 'contact,simulink_%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', solver{1}, tol, tol * 1e-3, scd, elapsed);
    end
end
fclose(file_id);
end

function [bounces, calls] = run_bounces(solver, tol)
g = 9.81; mu = 0.9; v_rest = 1e-10; end_time = 30;
f = @(t, y) [y(2); -g - 0.002 * y(2) * abs(y(2))];
opts = odeset('RelTol', tol, 'AbsTol', tol, 'Events', @ground);
t0 = 0; y = [10; 0]; bounces = zeros(1, 0); calls = 0;
while t0 < end_time
    sol = solver(f, [t0 end_time], y, opts);
    calls = calls + sol.stats.nfevals;
    if isempty(sol.ie)
        break
    end
    bounces(end + 1) = sol.xe(end); %#ok<AGROW>
    t0 = sol.xe(end); y = [0; -mu * sol.ye(2, end)];
    if y(2) < v_rest
        break
    end
end
end

function [value, terminal, direction] = ground(~, y)
value = y(1); terminal = 1; direction = -1;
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
end
hmax = hmax(:); wmax = wmax(:);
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

function build_bounce(model)
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
integrator = ['simulink/Continuous/Integrator,' newline 'Second-Order' newline 'Limited'];
add_block(integrator, [model '/ball'], 'ICX', '10', 'LimitX', 'on', 'UpperLimitX', 'inf', 'LowerLimitX', '0', ...
    'ICSourceDXDT', 'external', 'LimitDXDT', 'off', 'ReinitDXDTwhenXreachesSaturation', 'on');
add_block('simulink/Math Operations/Abs', [model '/abs_v']);
add_block('simulink/Math Operations/Product', [model '/v_absv']);
add_block('simulink/Math Operations/Gain', [model '/drag'], 'Gain', '-0.002');
add_block('simulink/Math Operations/Bias', [model '/acc'], 'Bias', '-9.81');
add_block('simulink/Math Operations/Gain', [model '/restitution'], 'Gain', '-0.9');
add_block('simulink/Sinks/Out1', [model '/x_out'], 'Port', '1');
add_line(model, 'ball/2', 'abs_v/1');
add_line(model, 'ball/2', 'v_absv/1');
add_line(model, 'abs_v/1', 'v_absv/2');
add_line(model, 'v_absv/1', 'drag/1');
add_line(model, 'drag/1', 'acc/1');
add_line(model, 'acc/1', 'ball/1');
add_line(model, 'ball/2', 'restitution/1');
add_line(model, 'restitution/1', 'ball/2');
add_line(model, 'ball/1', 'x_out/1');
set_param(model, 'StopTime', '30', 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'none');
end

function [out, elapsed] = simulink_sim(model, solver, rtol, atol)
set_param(model, 'FastRestart', 'off');
set_param(model, 'Solver', solver, 'RelTol', num2str(rtol), 'AbsTol', num2str(atol), 'FastRestart', 'on');
out = sim(model);
times = zeros(1, 7);
for run = 1:7
    start = tic; sim(model); times(run) = toc(start);
end
elapsed = mean(times(3:7));
set_param(model, 'FastRestart', 'off');
end

function [bounces, elapsed] = simulink_run(model, solver, rtol, atol)
[out, elapsed] = simulink_sim(model, solver, rtol, atol);
t = out.tout; x = out.yout(:, 1);
landing = find(x(2:end) == 0 & x(1:end - 1) > 0) + 1;
bounces = t(landing);
end

function [h, w] = contact_extrema(out)
% v의 부호가 바뀌는 앞뒤 두 행 중 큰 값을 극값으로 쓴다 (Hit Crossing이 그 시각에 걸음을 맞춘다).
t = out.tout; x = out.yout(:, 1); v = out.yout(:, 2); w_all = out.yout(:, 3);
h = 10; w = [];
for i = 2:numel(t)
    if v(i - 1) > 0 && v(i) <= 0
        h(end + 1) = max(x(i - 1), x(i)); %#ok<AGROW>
    elseif v(i - 1) < 0 && v(i) >= 0 && x(i) < 0
        w(end + 1) = max(w_all(i - 1), w_all(i)); %#ok<AGROW>
    end
end
h = h(:); w = w(:);
end
