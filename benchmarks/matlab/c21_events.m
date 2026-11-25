function c21_events(output_file)
% 작업 015: ARGESIM C21 튀는 공 두 문제를 MATLAB ode45, ode15s + Events (재시작 반복문)로 푼다.
% 사용: c21_events()            -> benchmarks/data/c21_matlab_events.csv
%       c21_events(output_file) -> 번갈아 측정의 한 회차 (docs/timing-method.md)
%
% 문제 (Körner, Breitenecker, SNE 26(2), 2016, 표준 변수; 기준해는 benchmarks/data/c21_reference_info.txt)
%   bounce_drag: 순간 충돌 (식 (10), (12), (13)), β = 0.002 1/m, [0, 30 s].
%                튐: x가 아래로 0을 지나면 v <- -0.9 v. 튐 직후 속도 < 1e-10 m/s이면 멈춘다.
%                scd = -log10(첫 30번 튐 시각의 최대 절대 오차 [s]). atol = rtol.
%   contact:     연속 접촉 (식 (17)~(22)), [0, 4.5 s] (10번째 접촉 시작 4.318 s 뒤까지).
%                비행 -> 접촉: x + w가 아래로 0을 지남. 접촉 -> 비행: f = -k x - d v가 아래로 0을 지남.
%                v = 0 사건(종료하지 않음)에서 x의 극대(h_max)와 접촉 중 w의 극대(w_max)를 기록한다.
%                scd = -log10(max(h_max(2..10), w_max(1..10)의 최대 상대 오차)). atol = 1e-3 rtol.
% 허용 오차: rtol = 10^-(3 + m/4), m = 0, 2, ..., 36 (1e-3 ~ 1e-12, 19점).
% 시간 (docs/timing-method.md 1단계): 0.1 s 이상으로 묶어 7번 재고, 처음 2번을 버린 평균 / 묶음 크기 [s].
% 정확도 지표를 만들 수 없으면 (튐 30번 미만, 극값 10개 미만) scd = NaN으로 쓴다.

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'c21_matlab_events.csv');
end
drag_reference = readmatrix(fullfile(data_folder, 'c21_bounces_drag.csv'));
drag_reference = drag_reference(:, 2);
reference = readtable(fullfile(data_folder, 'c21_contact_reference.csv'), 'TextType', 'string');
h_reference = reference.value(reference.kind == "apex");
w_reference = reference.value(reference.kind == "deepest");
h_reference = h_reference(2:10);
w_reference = w_reference(1:10);

file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
solvers = {@ode45, @ode15s};
names = {'ode45', 'ode15s'};
for s = 1:2
    for m = 0:2:36
        rtol = 10^(-(3 + m / 4));
        [bounces, calls] = run_bounces(solvers{s}, rtol);
        if numel(bounces) < 30
            scd = NaN;
        else
            scd = -log10(max(abs(bounces(1:30) - drag_reference(1:30))));
        end
        elapsed_s = batched_time(@() run_bounces(solvers{s}, rtol));
        fprintf(file_id, 'bounce_drag,%s,%.6e,%.6e,%.4f,0,0,%d,%.6e\n', names{s}, rtol, rtol, scd, calls, elapsed_s);

        [h, w, calls] = run_contact(solvers{s}, rtol);
        if numel(h) < 10 || numel(w) < 10
            scd = NaN;
        else
            errors = [abs(h(2:10) - h_reference) ./ abs(h_reference); abs(w(1:10) - w_reference) ./ abs(w_reference)];
            scd = -log10(max(errors));
        end
        elapsed_s = batched_time(@() run_contact(solvers{s}, rtol));
        fprintf(file_id, 'contact,%s,%.6e,%.6e,%.4f,0,0,%d,%.6e\n', names{s}, rtol, rtol * 1e-3, scd, calls, elapsed_s);
    end
end
fclose(file_id);
end

function [bounces, calls] = run_bounces(solver, rtol)
gravity = 9.81;
restitution = 0.9;
rest_speed = 1e-10;
end_time = 30;
rhs = @(t, y) [y(2); -gravity - 0.002 * y(2) * abs(y(2))];
options = odeset('RelTol', rtol, 'AbsTol', rtol, 'Events', @ground_event);
start_time = 0;
state = [10; 0];
bounces = zeros(0, 1);
calls = 0;
while start_time < end_time
    solution = solver(rhs, [start_time end_time], state, options);
    calls = calls + solution.stats.nfevals;
    if isempty(solution.ie)
        break
    end
    bounces(end + 1, 1) = solution.xe(end); %#ok<AGROW>
    start_time = solution.xe(end);
    state = [0; -restitution * solution.ye(2, end)];
    if state(2) < rest_speed
        break
    end
end
end

function [value, terminal, direction] = ground_event(~, y)
value = y(1);
terminal = 1;
direction = -1;
end

function [heights, depressions, calls] = run_contact(solver, rtol)
gravity = 9.81;
drag = 0.002;
stiffness = 1e6;
damping = 500;
end_time = 4.5;
heights = 10;
depressions = [];
calls = 0;
start_time = 0;
state = [10; 0; 0];
mode = 0;
flight = @(t, s) [s(2); -gravity - drag * s(2) * abs(s(2)); -(stiffness / damping) * s(3)];
contact = @(t, s) [s(2); -gravity - stiffness * s(1) - damping * s(2); -s(2)];
while start_time < end_time
    if mode == 0
        rhs = flight;
        events = @flight_events;
    else
        rhs = contact;
        events = @contact_events;
    end
    options = odeset('RelTol', rtol, 'AbsTol', rtol * 1e-3, 'Events', events);
    solution = solver(rhs, [start_time end_time], state, options);
    calls = calls + solution.stats.nfevals;
    for i = 1:numel(solution.ie)
        % 재시작 시각의 v = 0 사건은 버린다 (앞 구간에서 이미 기록했다).
        if solution.ie(i) == 2 && solution.xe(i) > start_time + 1e-9
            slope = rhs(solution.xe(i), solution.ye(:, i));
            if slope(2) < 0
                heights(end + 1, 1) = solution.ye(1, i); %#ok<AGROW>
            elseif mode == 1
                depressions(end + 1, 1) = solution.ye(3, i); %#ok<AGROW>
            end
        end
    end
    if isempty(solution.ie) || solution.ie(end) ~= 1
        break
    end
    start_time = solution.xe(end);
    state = solution.ye(:, end);
    mode = 1 - mode;
end
end

function [value, terminal, direction] = flight_events(~, s)
value = [s(1) + s(3); s(2)];
terminal = [1; 0];
direction = [-1; -1];
end

function [value, terminal, direction] = contact_events(~, s)
value = [-1e6 * s(1) - 500 * s(2); s(2)];
terminal = [1; 0];
direction = [-1; 0];
end

function elapsed_s = batched_time(solve)
solve();
single_timer = tic;
solve();
single_s = toc(single_timer);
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
