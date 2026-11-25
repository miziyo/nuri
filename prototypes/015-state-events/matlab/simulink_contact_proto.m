function simulink_contact_proto(reference_folder)
% Simulink 연속 접촉 모델의 정확도(기준해 대비 h_max, w_max)와 시간(Fast Restart)을 잰다.
ref = readtable(fullfile(reference_folder, 'continuous_reference.csv'), 'TextType', 'string');
h_ref = ref.value(ref.kind == "apex"); w_ref = ref.value(ref.kind == "deepest");
h_ref = h_ref(2:10); w_ref = w_ref(1:10);
model = c21_contact_model();
solvers = {'ode45', 'ode15s'};
for s = 1:2
    set_param(model, 'FastRestart', 'off');
    set_param(model, 'Solver', solvers{s}, 'RelTol', '1e-6', 'AbsTol', '1e-9', 'FastRestart', 'on');
    sim(model);
    fprintf('%-7s %-10s %10s %10s %6s %10s\n', solvers{s}, 'tol', 'h relerr', 'w relerr', 'nh', 'run_s');
    for m = 0:4:24
        tol = 10^(-(4 + m / 4));
        set_param(model, 'RelTol', num2str(tol), 'AbsTol', num2str(tol * 1e-3));
        out = sim(model);
        [h, w] = extrema(out);
        if numel(h) < 10 || numel(w) < 10
            fprintf('%-7s %-10.3e  only %d h, %d w\n', solvers{s}, tol, numel(h), numel(w));
            continue
        end
        h = h(:); w = w(:); h_err = max(abs(h(2:10) - h_ref) ./ abs(h_ref));
        w_err = max(abs(w(1:10) - w_ref) ./ abs(w_ref));
        times = zeros(1, 5);
        for repeat = 1:5
            start = tic; sim(model); times(repeat) = toc(start);
        end
        fprintf('%-7s %-10.3e %10.3e %10.3e %6d %10.4e\n', solvers{s}, tol, h_err, w_err, numel(h), median(times));
    end
end
set_param(model, 'FastRestart', 'off');
end

function [h, w] = extrema(out)
% v = 0 교차가 일어난 걸음에서 x의 극대와, 접촉 중 w의 극대를 고른다.
t = out.tout; y = out.yout;
x = y(:, 1); v = y(:, 2); w_all = y(:, 3); hit = y(:, 4);
h = 10; w = [];
idx = find(hit > 0.5);
for i = idx'
    if t(i) <= 1e-9
        continue
    end
    % 교차 직전과 직후의 속도 부호로 극대와 극소를 나눈다.
    before = v(max(i - 1, 1)); after = v(min(i + 1, numel(v)));
    if before > 0 && after <= 0
        h(end + 1) = x(i); %#ok<AGROW>
    elseif before < 0 && after >= 0 && w_all(i) > 0 && x(i) <= 0
        w(end + 1) = w_all(i); %#ok<AGROW>
    end
end
end
