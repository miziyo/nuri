function simulink_bounce_proto(reference_folder)
% 순간 충돌 튀는 공 (Heitmann 외 2021, 그림 2): 제한 2차 적분기가 x = 0에서 dx/dt를 -mu v로 다시 정한다.
% 정확도: 첫 100번 튐 시각과 마지막 튐 시각 (기준해 대비). 시간: Fast Restart, 5번의 중앙값.
cases = {{'0', 'bounces_linear.csv'}, {'0.002', 'bounces_drag.csv'}};
model = 'c21_bounce';
for c = 1:2
    reference = readmatrix(fullfile(reference_folder, cases{c}{2}));
    reference = reference(:, 2);
    build(model, cases{c}{1});
    for solver = {'ode45', 'ode15s'}
        set_param(model, 'FastRestart', 'off');
        set_param(model, 'Solver', solver{1}, 'RelTol', '1e-6', 'AbsTol', '1e-6', 'FastRestart', 'on');
        sim(model);
        fprintf('drag %s %-7s %-10s %12s %12s %6s %10s\n', cases{c}{1}, solver{1}, 'tol', 'max|dt|100', 'last err', 'count', 'run_s');
        for m = 0:4:24
            tol = 10^(-(4 + m / 4));
            set_param(model, 'RelTol', num2str(tol), 'AbsTol', num2str(tol));
            try
                out = sim(model);
            catch err
                fprintf('drag %s %-7s %-10.3e failed: %s\n', cases{c}{1}, solver{1}, tol, err.message(1:min(80, end)));
                continue
            end
            t = out.tout; x = out.yout(:, 1);
            landing = find(x(2:end) == 0 & x(1:end - 1) > 0) + 1;
            bounces = t(landing);
            n = min(100, numel(bounces));
            worst = max(abs(bounces(1:n) - reference(1:n)));
            last_err = bounces(end) - reference(end);
            times = zeros(1, 5);
            for repeat = 1:5
                start = tic; sim(model); times(repeat) = toc(start);
            end
            fprintf('drag %s %-7s %-10.3e %12.3e %12.3e %6d %10.4e\n', cases{c}{1}, solver{1}, tol, worst, last_err, numel(bounces), median(times));
        end
        set_param(model, 'FastRestart', 'off');
    end
end
end

function build(model, drag)
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
integrator = ['simulink/Continuous/Integrator,' newline 'Second-Order' newline 'Limited'];
add_block(integrator, [model '/ball'], 'ICX', '10', 'LimitX', 'on', 'UpperLimitX', 'inf', 'LowerLimitX', '0', ...
    'ICSourceDXDT', 'external', 'LimitDXDT', 'off', 'ReinitDXDTwhenXreachesSaturation', 'on');
add_block('simulink/Math Operations/Abs', [model '/abs_v']);
add_block('simulink/Math Operations/Product', [model '/v_absv']);
add_block('simulink/Math Operations/Gain', [model '/drag'], 'Gain', ['-' drag]);
add_block('simulink/Math Operations/Bias', [model '/acc'], 'Bias', '-9.81');
add_block('simulink/Math Operations/Gain', [model '/restitution'], 'Gain', '-0.9');
add_block('simulink/Sinks/Out1', [model '/x_out'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/v_out'], 'Port', '2');
add_line(model, 'ball/2', 'abs_v/1');
add_line(model, 'ball/2', 'v_absv/1');
add_line(model, 'abs_v/1', 'v_absv/2');
add_line(model, 'v_absv/1', 'drag/1');
add_line(model, 'drag/1', 'acc/1');
add_line(model, 'acc/1', 'ball/1');
add_line(model, 'ball/2', 'restitution/1');
add_line(model, 'restitution/1', 'ball/2');
add_line(model, 'ball/1', 'x_out/1');
add_line(model, 'ball/2', 'v_out/1');
set_param(model, 'StopTime', '30', 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on');
end
