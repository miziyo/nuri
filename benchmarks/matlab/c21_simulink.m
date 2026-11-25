function c21_simulink(output_file)
% 작업 015: ARGESIM C21 튀는 공 두 문제를 Simulink ode45, ode15s로 푼다 (NuriSystem과 비교).
% 사용: c21_simulink()            -> benchmarks/data/c21_simulink_events.csv
%       c21_simulink(output_file) -> 번갈아 측정의 한 회차 (docs/timing-method.md)
%
% 모델은 Heitmann, Junglas, Petrucha, SNE 31(1), 2021의 그림을 기본 블록으로 다시 만든다.
%   bounce_drag: 그림 2. "Integrator, Second-Order Limited" (x 하한 0, 하한에서 dx/dt를 외부 입력 -0.9 v로
%                다시 정함). 멈춤은 Simulink 자체의 포화로 일어난다 (Nuri의 멈춤 속도 규칙과 다름; 첫 30번 튐에는
%                영향이 없다). 튐 시각: x가 0이 된 출력 행.
%   contact:     그림 4~6. 적분기 v, x, w, Switch 3개, Hit Crossing(하강) + 트리거 서브시스템(모드 뒤집기) + Memory.
%                v = 0 Hit Crossing(양쪽)이 극값 시각에 걸음을 맞춘다. 극값은 v의 부호가 바뀌는 앞뒤 두 행 중
%                큰 값이다 (prototypes/015-state-events/matlab/simulink_fidelity.m에서 표 2와 맞춤을 확인).
% 문제 정의, 허용 오차, scd는 c21_events.m과 같다. contact의 AbsTol = 1e-3 RelTol.
% 시간: Fast Restart로 컴파일을 뺀 sim() 한 번의 벽시계 시간. 7번 재고 처음 2번을 버린 평균 [s].

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'c21_simulink_events.csv');
end
drag_reference = readmatrix(fullfile(data_folder, 'c21_bounces_drag.csv'));
drag_reference = drag_reference(:, 2);
reference = readtable(fullfile(data_folder, 'c21_contact_reference.csv'), 'TextType', 'string');
h_reference = reference.value(reference.kind == "apex");
w_reference = reference.value(reference.kind == "deepest");
h_reference = h_reference(2:10);
w_reference = w_reference(1:10);

bounce_model = build_bounce_model();
contact_model = build_contact_model();
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
for solver = {'ode45', 'ode15s'}
    for m = 0:2:36
        rtol = 10^(-(3 + m / 4));
        [out, elapsed_s] = timed_sim(bounce_model, solver{1}, rtol, rtol);
        time_s = out.tout;
        x = out.yout(:, 1);
        landing = find(x(2:end) == 0 & x(1:end - 1) > 0) + 1;
        bounces = time_s(landing);
        if numel(bounces) < 30
            scd = NaN;
        else
            scd = -log10(max(abs(bounces(1:30) - drag_reference(1:30))));
        end
        fprintf(file_id, 'bounce_drag,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', solver{1}, rtol, rtol, scd, elapsed_s);

        [out, elapsed_s] = timed_sim(contact_model, solver{1}, rtol, rtol * 1e-3);
        [h, w] = contact_extrema(out);
        if numel(h) < 10 || numel(w) < 10
            scd = NaN;
        else
            errors = [abs(h(2:10) - h_reference) ./ abs(h_reference); abs(w(1:10) - w_reference) ./ abs(w_reference)];
            scd = -log10(max(errors));
        end
        fprintf(file_id, 'contact,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', solver{1}, rtol, rtol * 1e-3, scd, elapsed_s);
    end
end
fclose(file_id);
close_system(bounce_model, 0);
close_system(contact_model, 0);
end

function [out, elapsed_s] = timed_sim(model, solver, rtol, atol)
set_param(model, 'FastRestart', 'off');
set_param(model, 'Solver', solver, 'RelTol', num2str(rtol), 'AbsTol', num2str(atol), 'FastRestart', 'on');
out = sim(model);
run_s = zeros(1, 7);
for run = 1:7
    timer = tic;
    sim(model);
    run_s(run) = toc(timer);
end
elapsed_s = mean(run_s(3:7));
set_param(model, 'FastRestart', 'off');
end

function [heights, depressions] = contact_extrema(out)
time_s = out.tout;
x = out.yout(:, 1);
v = out.yout(:, 2);
w = out.yout(:, 3);
heights = 10;
depressions = [];
for i = 2:numel(time_s)
    if v(i - 1) > 0 && v(i) <= 0
        heights(end + 1, 1) = max(x(i - 1), x(i)); %#ok<AGROW>
    elseif v(i - 1) < 0 && v(i) >= 0 && x(i) < 0
        depressions(end + 1, 1) = max(w(i - 1), w(i)); %#ok<AGROW>
    end
end
end

function model = build_bounce_model()
model = 'c21_bounce';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
limited = ['simulink/Continuous/Integrator,' newline 'Second-Order' newline 'Limited'];
add_block(limited, [model '/ball'], 'ICX', '10', 'LimitX', 'on', 'UpperLimitX', 'inf', 'LowerLimitX', '0', ...
    'ICSourceDXDT', 'external', 'LimitDXDT', 'off', 'ReinitDXDTwhenXreachesSaturation', 'on');
add_block('simulink/Math Operations/Abs', [model '/speed']);
add_block('simulink/Math Operations/Product', [model '/v_speed']);
add_block('simulink/Math Operations/Gain', [model '/drag'], 'Gain', '-0.002');
add_block('simulink/Math Operations/Bias', [model '/acceleration'], 'Bias', '-9.81');
add_block('simulink/Math Operations/Gain', [model '/restitution'], 'Gain', '-0.9');
add_block('simulink/Sinks/Out1', [model '/x_out'], 'Port', '1');
add_line(model, 'ball/2', 'speed/1');
add_line(model, 'ball/2', 'v_speed/1');
add_line(model, 'speed/1', 'v_speed/2');
add_line(model, 'v_speed/1', 'drag/1');
add_line(model, 'drag/1', 'acceleration/1');
add_line(model, 'acceleration/1', 'ball/1');
add_line(model, 'ball/2', 'restitution/1');
add_line(model, 'restitution/1', 'ball/2');
add_line(model, 'ball/1', 'x_out/1');
set_param(model, 'StopTime', '30', 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'none');
end

function model = build_contact_model()
model = 'c21_contact';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
hit_crossing = ['simulink/Discontinuities/Hit ' newline 'Crossing'];
add_block('simulink/Continuous/Integrator', [model '/v_int'], 'InitialCondition', '0');
add_block('simulink/Continuous/Integrator', [model '/x_int'], 'InitialCondition', '10');
add_block('simulink/Continuous/Integrator', [model '/w_int'], 'InitialCondition', '0');
add_block('simulink/Math Operations/Abs', [model '/abs_v']);
add_block('simulink/Math Operations/Product', [model '/v_absv']);
add_block('simulink/Math Operations/Gain', [model '/drag'], 'Gain', '-0.002');
add_block('simulink/Math Operations/Bias', [model '/flight_acc'], 'Bias', '-9.81');
add_block('simulink/Math Operations/Gain', [model '/kx'], 'Gain', '-1e6');
add_block('simulink/Math Operations/Gain', [model '/dv'], 'Gain', '-500');
add_block('simulink/Math Operations/Sum', [model '/force'], 'Inputs', '++');
add_block('simulink/Math Operations/Bias', [model '/contact_acc'], 'Bias', '-9.81');
add_block('simulink/Math Operations/Gain', [model '/minus_v'], 'Gain', '-1');
add_block('simulink/Math Operations/Gain', [model '/relax'], 'Gain', '-1e6/500');
add_block('simulink/Math Operations/Sum', [model '/y'], 'Inputs', '++');
switch_parameters = {'Criteria', 'u2 > Threshold', 'Threshold', '0.5'};
add_block('simulink/Signal Routing/Switch', [model '/acc_switch'], switch_parameters{:});
add_block('simulink/Signal Routing/Switch', [model '/wdot_switch'], switch_parameters{:});
add_block('simulink/Signal Routing/Switch', [model '/event_switch'], switch_parameters{:});
add_block('simulink/Discrete/Memory', [model '/memory']);
add_block(hit_crossing, [model '/hit'], 'HitCrossingOffset', '0', 'HitCrossingDirection', 'falling', ...
    'ShowOutputPort', 'on');
add_block('simulink/Ports & Subsystems/Triggered Subsystem', [model '/toggle']);
delete_line([model '/toggle'], 'In1/1', 'Out1/1');
delete_block([model '/toggle/In1']);
set_param([model '/toggle/Trigger'], 'TriggerType', 'rising');
add_block('simulink/Discrete/Unit Delay', [model '/toggle/previous'], 'InitialCondition', '0', 'SampleTime', '-1');
add_block('simulink/Math Operations/Bias', [model '/toggle/flip_bias'], 'Bias', '1');
add_block('simulink/Math Operations/Gain', [model '/toggle/flip_gain'], 'Gain', '-1');
add_line([model '/toggle'], 'previous/1', 'flip_gain/1');
add_line([model '/toggle'], 'flip_gain/1', 'flip_bias/1');
add_line([model '/toggle'], 'flip_bias/1', 'Out1/1');
add_line([model '/toggle'], 'flip_bias/1', 'previous/1');
set_param([model '/toggle/Out1'], 'InitialOutput', '0');
add_block(hit_crossing, [model '/v_zero'], 'HitCrossingOffset', '0', 'HitCrossingDirection', 'either', ...
    'ShowOutputPort', 'on');
add_block('simulink/Sinks/Terminator', [model '/v_zero_end']);
add_block('simulink/Sinks/Out1', [model '/x_out'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/v_out'], 'Port', '2');
add_block('simulink/Sinks/Out1', [model '/w_out'], 'Port', '3');
add_line(model, 'v_int/1', 'x_int/1');
add_line(model, 'v_int/1', 'abs_v/1');
add_line(model, 'v_int/1', 'v_absv/1');
add_line(model, 'abs_v/1', 'v_absv/2');
add_line(model, 'v_absv/1', 'drag/1');
add_line(model, 'drag/1', 'flight_acc/1');
add_line(model, 'x_int/1', 'kx/1');
add_line(model, 'v_int/1', 'dv/1');
add_line(model, 'kx/1', 'force/1');
add_line(model, 'dv/1', 'force/2');
add_line(model, 'force/1', 'contact_acc/1');
add_line(model, 'contact_acc/1', 'acc_switch/1');
add_line(model, 'memory/1', 'acc_switch/2');
add_line(model, 'flight_acc/1', 'acc_switch/3');
add_line(model, 'acc_switch/1', 'v_int/1');
add_line(model, 'v_int/1', 'minus_v/1');
add_line(model, 'w_int/1', 'relax/1');
add_line(model, 'minus_v/1', 'wdot_switch/1');
add_line(model, 'memory/1', 'wdot_switch/2');
add_line(model, 'relax/1', 'wdot_switch/3');
add_line(model, 'wdot_switch/1', 'w_int/1');
add_line(model, 'x_int/1', 'y/1');
add_line(model, 'w_int/1', 'y/2');
add_line(model, 'force/1', 'event_switch/1');
add_line(model, 'memory/1', 'event_switch/2');
add_line(model, 'y/1', 'event_switch/3');
add_line(model, 'event_switch/1', 'hit/1');
add_line(model, 'hit/1', 'toggle/Trigger');
add_line(model, 'toggle/1', 'memory/1');
add_line(model, 'v_int/1', 'v_zero/1');
add_line(model, 'v_zero/1', 'v_zero_end/1');
add_line(model, 'x_int/1', 'x_out/1');
add_line(model, 'v_int/1', 'v_out/1');
add_line(model, 'w_int/1', 'w_out/1');
set_param(model, 'StopTime', '4.5', 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on');
end
