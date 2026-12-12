function heat_probe(wF0, effs, restitution, direction, tau, stop_time)
% 051b 시험 9: F가 움직일 때 충돌 열이 어떤 식인지 본다.
% 외부 토크 없음. J_B = 0.01 (ω 10), J_F = 0.02 (ω wF0), 기어비 2, tau 1e-3 s (열이 바로 들어간다), 열 질량 50 J/K.
% 충돌마다 ω 점프로 충격량 P와 상대 속도 v⁻, v⁺를 구하고 두 식을 비교한다:
%   식 A: P (v⁻ + v⁺)/2 (Hard Stop 자리 소산)
%   식 B: 운동 에너지 감소 (기어의 충격 손실 포함)
if nargin < 1, wF0 = 3; end
if nargin < 2, effs = {'[0.9, 0.9, 0.9]'}; end
if nargin < 3, restitution = 0.5; end
if nargin < 4, direction = 'opposite'; end
if nargin < 5, tau = 1e-3; end
if nargin < 6, stop_time = 0.05; end
r = 0.1; g = 2; JB = 0.01; JF = 0.02; C = 50;
s = -1; if strcmp(direction, 'same'), s = 1; end
for eff = effs
    model = 'heat_probe_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
    add_block('nesl_utility/Solver Configuration', [model '/S']);
    add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JB'], 'inertia', num2str(JB), ...
        'w_specify', 'on', 'w_priority', 'High', 'w', '10', 'w_unit', 'rad/s');
    add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JF'], 'inertia', num2str(JF), ...
        'w_specify', 'on', 'w_priority', 'High', 'w', num2str(wF0), 'w_unit', 'rad/s');
    add_block('sdl_lib/Gears/Simple Gear', [model '/G'], 'enable_backlash', 'true', 'ratio', num2str(g), ...
        'rotation_direction', ['sdl.enum.shaftOutputDirection.' direction], ...
        'friction_model', 'sdl.enum.gear_efficiencies_load.temperature', 'efficiency_TLU', eff{1}, ...
        'hardstop_model', 'simscape.enum.hardstop.modechart', 'backlash_distance', '1', 'r_base', num2str(r), ...
        'backlash_distance_unit', 'mm', 'tau', num2str(tau), 'coeff_rest', num2str(restitution), 'thermal_mass', num2str(C));
    ph = @(n) get_param([model '/' n], 'PortHandles');
    add_line(model, ph('S').RConn(1), ph('JB').LConn(1), 'autorouting', 'on');
    add_line(model, ph('JB').LConn(1), ph('G').LConn(1), 'autorouting', 'on');
    add_line(model, ph('G').RConn(1), ph('JF').LConn(1), 'autorouting', 'on');
    set_param(model, 'StopTime', num2str(stop_time), 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
        'MaxStep', '1e-5', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off');
    warning_state = warning('off', 'all');
    out = sim(model);
    warning(warning_state);
    t = out.simlog.JB.w.series.time;
    wB = out.simlog.JB.w.series.values('rad/s');
    wF = interp1(out.simlog.JF.w.series.time, out.simlog.JF.w.series.values('rad/s'), t);
    T = interp1(out.simlog.G.temperature.series.time, out.simlog.G.temperature.series.values('K'), t);
    % 충돌: 자유 구간에는 토크가 없으므로 ω가 바뀐 곳이 충돌이다.
    jumps = find(abs(diff(wB)) > 1e-6);
    EA = 0; EB = 0; predicted = 0;
    for k = jumps'
        P = -JB * (wB(k + 1) - wB(k)) / r;
        vm = r * (wB(k) - s * g * wF(k));
        vp = r * (wB(k + 1) - s * g * wF(k + 1));
        EA = EA + P * (vm + vp) / 2;
        kap = (wF(k + 1) - wF(k)) * JF / (s * g * r * P);
        % 예측: 저장소 몫 P (v⁻ + v⁺)/2 (τ로 나감) + 기어 충격 손실 P r s g (1 − κ) ω_F⁻ (바로)
        predicted = predicted + P * (vm + vp) / 2 * (1 - exp(-(t(end) - t(k)) / tau)) + P * r * s * g * (1 - kap) * wF(k);
        EB = EB + 0.5 * JB * (wB(k)^2 - wB(k + 1)^2) + 0.5 * JF * (wF(k)^2 - wF(k + 1)^2);
        kappa = (wF(k + 1) - wF(k)) * JF / (s * g * r * P);
        fprintf('  impact t %.6f  vm %+.5f vp %+.5f  P %+.5e  kappa %.8f  A %.6e  B %.6e\n', t(k), vm, vp, P, kappa, P * (vm + vp) / 2, ...
            0.5 * JB * (wB(k)^2 - wB(k + 1)^2) + 0.5 * JF * (wF(k)^2 - wF(k + 1)^2));
    end
    fprintf('%s wF0 %g: C dT %.8e  predicted %.8e  sum A %.8e  sum B %.8e  impacts %d  T0 %.4f\n', eff{1}, wF0, C * (T(end) - T(1)), predicted, EA, EB, numel(jumps), T(1));
    close_system(model, 0);
end
end
