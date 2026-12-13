function tau_probe(output_folder, taus, effs, restitution)
if nargin < 2, taus = [0.1, 1]; end
if nargin < 3, effs = {'[1, 1, 1]', '[0.9, 0.9, 0.9]'}; end
if nargin < 4, restitution = 0.5; end
% 051b 시험 3: 반발 계수 (modechart) 백래시와 온도 손실 모델에서 tau ("Hard stop thermal time constant")의 뜻.
% 외부 토크 없음. J_B = 0.01, 처음 ω_B = 10 rad/s, J_F = 0.02 정지. 기어비 2, 효율 표 [1 1 1] (맞물림 손실 0).
% 충돌 손실 에너지가 열 질량 (50 J/K)의 온도로 어떻게 들어가는지 본다.
% CSV 열: t, ω_B, ω_F, T, x.
for tau = taus
    for eff = effs
        model = 'tau_probe_model';
        if bdIsLoaded(model), close_system(model, 0); end
        new_system(model);
        load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
        add_block('nesl_utility/Solver Configuration', [model '/S']);
        add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JB'], 'inertia', '0.01', ...
            'w_specify', 'on', 'w_priority', 'High', 'w', '10', 'w_unit', 'rad/s');
        add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JF'], 'inertia', '0.02');
        add_block('sdl_lib/Gears/Simple Gear', [model '/G'], 'enable_backlash', 'true', ...
            'friction_model', 'sdl.enum.gear_efficiencies_load.temperature', 'efficiency_TLU', eff{1}, ...
            'hardstop_model', 'simscape.enum.hardstop.modechart', 'backlash_distance', '1', ...
            'backlash_distance_unit', 'mm', 'tau', num2str(tau), 'coeff_rest', num2str(restitution), 'thermal_mass', '50');
        ph = @(n) get_param([model '/' n], 'PortHandles');
        add_line(model, ph('S').RConn(1), ph('JB').LConn(1), 'autorouting', 'on');
        add_line(model, ph('JB').LConn(1), ph('G').LConn(1), 'autorouting', 'on');
        add_line(model, ph('G').RConn(1), ph('JF').LConn(1), 'autorouting', 'on');
        set_param(model, 'StopTime', '1', 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
            'MaxStep', '1e-4', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off');
        warning_state = warning('off', 'all');
        out = sim(model);
        warning(warning_state);
        g = out.simlog.G;
        t = out.simlog.JB.w.series.time;
        col = @(s, u) interp1(s.time, s.values(u), t);
        wB = col(out.simlog.JB.w.series, 'rad/s');
        wF = col(out.simlog.JF.w.series, 'rad/s');
        T = col(g.temperature.series, 'K');
        x = col(g.x_backlash.series, 'm');
        name = sprintf('tau_%g_e_%g_eff_%s', tau, restitution, strrep(strrep(strrep(eff{1}, '[', ''), ']', ''), ', ', '_'));
        writematrix([t, wB, wF, T, x], fullfile(output_folder, [name '.csv']));
        E = 0.5 * 0.01 * wB.^2 + 0.5 * 0.02 * wF.^2;
        fprintf('%-28s E0 %.6f E_end %.6f lost %.6e  C*dT_end %.6e\n', name, E(1), E(end), E(1) - E(end), 50 * (T(end) - T(1)));
        close_system(model, 0);
    end
end
end
