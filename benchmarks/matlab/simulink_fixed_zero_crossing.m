function rows = simulink_fixed_zero_crossing(drag_kind)
% 고정 간격 Simulink 풀이기(ode1, ode2, ode4)의 영점 교차 검출 정확도.
% 선형 저항 공 (drag_kind = "linear", c = 0.1) 또는 C21 이차 저항 (drag_kind = "quadratic", beta = 0.002).
% sldemo_bounce 방식: 위치 적분기(하한 0), 속도 적분기(위치의 하강 교차에서 리셋, 초깃값 = -0.9 * 상태 포트).
model = "nuri_fixed_zc";
if bdIsLoaded(model); close_system(model, 0); end
new_system(model);
add_block("simulink/Sources/Constant", model + "/g", "Value", "-9.81");
add_block("simulink/Math Operations/Sum", model + "/acc", "Inputs", "++");
add_block("simulink/Continuous/Integrator", model + "/vel", "ExternalReset", "falling", ...
    "InitialConditionSource", "external", "ShowStatePort", "on");
add_block("simulink/Continuous/Integrator", model + "/pos", "InitialCondition", "10", ...
    "LimitOutput", "on", "LowerSaturationLimit", "0", "UpperSaturationLimit", "inf");
add_block("simulink/Math Operations/Gain", model + "/rest", "Gain", "-0.9");
add_block("simulink/Sources/Constant", model + "/v0", "Value", "0");
add_block("simulink/Signal Routing/Switch", model + "/ic", "Criteria", "u2 > Threshold", "Threshold", "0.5");
add_block("simulink/Sources/Clock", model + "/clock");
add_block("simulink/Logic and Bit Operations/Compare To Constant", model + "/first", "relop", "<=", "const", "0");
if drag_kind == "linear"
    add_block("simulink/Math Operations/Gain", model + "/drag", "Gain", "-0.1");
    add_line(model, "vel/1", "drag/1");
else
    add_block("simulink/Math Operations/Abs", model + "/abs");
    add_block("simulink/Math Operations/Product", model + "/vv");
    add_block("simulink/Math Operations/Gain", model + "/drag", "Gain", "-0.002");
    add_line(model, "vel/1", "abs/1");
    add_line(model, "vel/1", "vv/1");
    add_line(model, "abs/1", "vv/2");
    add_line(model, "vv/1", "drag/1");
end
add_line(model, "g/1", "acc/1");
add_line(model, "drag/1", "acc/2");
add_line(model, "acc/1", "vel/1");
add_line(model, "vel/1", "pos/1");
add_line(model, "pos/1", "vel/2");
% 초깃값: t = 0이면 v0, 그 뒤는 -0.9 * 상태 포트.
add_line(model, "clock/1", "first/1");
add_line(model, "first/1", "ic/2");
add_line(model, "v0/1", "ic/1");
vel_ports = get_param(model + "/vel", "PortHandles");
rest_ports = get_param(model + "/rest", "PortHandles");
add_line(model, vel_ports.State, rest_ports.Inport(1));
add_line(model, "rest/1", "ic/3");
add_line(model, "ic/1", "vel/3");
add_block("simulink/Sinks/To Workspace", model + "/vout", "VariableName", "v_log", "SaveFormat", "Timeseries");
add_line(model, "pos/1", "vout/1");

solvers = ["ode1", "ode2", "ode4"];
rows = {};
for s = 1:3
    for h = [0.08 0.04 0.02 0.01 0.005 2.5e-3 1.25e-3 1e-3 5e-4 2e-4 1e-4]
        for zc = ["on", "off"]
            set_param(model, "SolverType", "Fixed-step", "Solver", solvers(s), "FixedStep", num2str(h, 17), ...
                "StopTime", "15", "EnableFixedStepZeroCrossing", zc, "SaveOutput", "off", "ReturnWorkspaceOutputs", "on");
            try
                out = sim(model);
                v = out.v_log;
                t = v.Time;
                y = v.Data(:);
                keep = t <= 13.5;
                err = max(abs(y(keep) - exact_position(t(keep))));
                rows(end+1, :) = {solvers(s), h, zc, err}; %#ok<AGROW>
            catch err
                rows(end+1, :) = {solvers(s), h, zc, NaN}; %#ok<AGROW>
            end
        end
    end
end
close_system(model, 0);
end

function x = exact_position(t)
% 선형 저항 공의 닫힌 해 (c = 0.1, g = 9.81, e = 0.9). 튐 시각은 fzero로 찾는다.
c = 0.1; g = 9.81; e = 0.9;
starts = 0; x0s = 10; v0s = 0;
for k = 1:14
    x0 = x0s(end); v0 = v0s(end);
    pos = @(s) x0 + (v0 + g/c) * (1 - exp(-c*s)) / c - g*s/c;
    vel = @(s) (v0 + g/c) * exp(-c*s) - g/c;
    if k == 1; guess = [0.5 3]; else; guess = [1e-6 * (2*v0/g) + 0.5*(2*v0/g), 2*v0/g * 1.1]; end
    tau = fzero(pos, guess, optimset("TolX", 1e-16));
    starts(end+1) = starts(end) + tau; %#ok<AGROW>
    x0s(end+1) = 0; v0s(end+1) = -e * vel(tau); %#ok<AGROW>
end
x = zeros(size(t));
for i = 1:numel(t)
    k = find(starts <= t(i), 1, "last");
    s = t(i) - starts(k);
    x(i) = x0s(k) + (v0s(k) + g/c) * (1 - exp(-c*s)) / c - g*s/c;
end
end
