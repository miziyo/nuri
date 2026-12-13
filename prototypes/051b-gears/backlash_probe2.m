function backlash_probe2(output_folder)
% 051b 시험 2: 백래시와 다른 손실 모델의 조합, 점성 마찰, 열 시간 상수 tau.
% 모델: 토크 원천 (sin 2πt + 0.3) → J_B → Simple Gear (백래시) → J_F (+ 감쇠기 0.05).
% 각 경우의 기록 (tB, tF, B.w, F.w, x_backlash, f_hardstop, 온도)을 CSV로 쓴다.
% 열: t, ω_B, ω_F, tB, tF, x, f, T (온도 없으면 NaN), damperB.w, damperB.t.
cases = {
    'ld_smooth',   {'friction_model', 'sdl.enum.gear_efficiencies_load.loadDependent', 'hardstop_model', 'simscape.enum.hardstop.smooth'};
    'ld_modechart', {'friction_model', 'sdl.enum.gear_efficiencies_load.loadDependent', 'hardstop_model', 'simscape.enum.hardstop.modechart'};
    'temp_fulldamped', {'friction_model', 'sdl.enum.gear_efficiencies_load.temperature', 'hardstop_model', 'simscape.enum.hardstop.fulldamped'};
    'temp_modechart_tau01', {'friction_model', 'sdl.enum.gear_efficiencies_load.temperature', 'hardstop_model', 'simscape.enum.hardstop.modechart', 'tau', '0.1'};
    'temp_modechart_tau10', {'friction_model', 'sdl.enum.gear_efficiencies_load.temperature', 'hardstop_model', 'simscape.enum.hardstop.modechart', 'tau', '10'};
    'tl_smooth',   {'friction_model', 'sdl.enum.gear_efficiencies_load.temperatureLoad', 'hardstop_model', 'simscape.enum.hardstop.smooth'};
    'visc_smooth', {'friction_model', 'sdl.enum.gear_efficiencies_load.constant', 'hardstop_model', 'simscape.enum.hardstop.smooth', 'mu_visc', '[0.01, 0.02]'};
    'x0_modechart', {'friction_model', 'sdl.enum.gear_efficiencies_load.off', 'hardstop_model', 'simscape.enum.hardstop.modechart', 'x_backlash_specify', 'on', 'x_backlash_priority', 'High', 'x_backlash', '0.3', 'x_backlash_unit', 'mm'};
    'x0_smooth', {'friction_model', 'sdl.enum.gear_efficiencies_load.off', 'hardstop_model', 'simscape.enum.hardstop.smooth', 'x_backlash_specify', 'on', 'x_backlash_priority', 'High', 'x_backlash', '0.3', 'x_backlash_unit', 'mm'};
    };
for i = 1:size(cases, 1)
    name = cases{i, 1};
    try
        cols = run_case(cases{i, 2});
        writematrix(cols, fullfile(output_folder, ['probe2_' name '.csv']));
        fprintf('%-22s rows %d  wF_end %.10f  x range [%.4g, %.4g] mm  T_end %.6f\n', name, size(cols, 1), ...
            cols(end, 3), min(cols(:, 6)) * 1e3, max(cols(:, 6)) * 1e3, cols(end, 8));
    catch err
        fprintf('%-22s ERROR %s\n', name, err.message);
    end
end
end

function cols = run_case(extra)
model = 'backlash_probe2_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/RefR']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'RefR').LConn(1));
add_block('simulink/Sources/Sine Wave', [model '/Sin'], 'Amplitude', '1', 'Frequency', '2*pi', 'Bias', '0.3', 'SampleTime', '0');
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'Unit', 'N*m', 'FilteringAndDerivatives', 'zero');
add_line(model, 'Sin/1', 'SPS/1');
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src']);
link(model, ports(model, 'SPS').RConn(1), ports(model, 'Src').RConn(1));
link(model, ports(model, 'Src').RConn(2), ports(model, 'RefR').LConn(1));
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JB'], 'inertia', '0.01');
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/JF'], 'inertia', '0.02');
add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', [model '/DF'], 'D', '0.05');
link(model, ports(model, 'Src').LConn(1), ports(model, 'JB').LConn(1));
link(model, ports(model, 'DF').LConn(1), ports(model, 'JF').LConn(1));
link(model, ports(model, 'DF').RConn(1), ports(model, 'RefR').LConn(1));
params = [{'ratio', gear_ratio_text(), 'rotation_direction', ['sdl.enum.shaftOutputDirection.' gear_direction_text()], 'efficiency', '0.8', ...
    'enable_backlash', 'true', 'backlash_distance', '1', 'backlash_distance_unit', 'mm', 'r_base', '0.1', ...
    'transition', '0.1', 'transition_unit', 'mm', 'backlash_stiffness', '1e6', 'backlash_damping', '1e3', ...
    'coeff_rest', '0.7', 'v_tol', '1e-3', 'f_tol', '1e-3'}, extra];
add_block('sdl_lib/Gears/Simple Gear', [model '/G'], params{:});
gp = ports(model, 'G');
link(model, ports(model, 'JB').LConn(1), gp.LConn(1));
link(model, gp.RConn(1), ports(model, 'JF').LConn(1));
if numel(gp.LConn) > 1 || numel(gp.RConn) > 1
    % 열 포트: 이상 온도원 없이 열 질량만 둔다 (블록 안 열 질량).
end
set_param(model, 'StopTime', '2', 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
    'MaxStep', '1e-4', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off');
set_param([model '/Solver'], 'UseLocalSolver', 'off');
warning_state = warning('off', 'all');
out = sim(model);
warning(warning_state);
g = out.simlog.G;
t = g.tB.series.time;
col = @(s, u) interp1(s.time, s.values(u), t);
wB = col(out.simlog.JB.w.series, 'rad/s');
wF = col(out.simlog.JF.w.series, 'rad/s');
tB = col(g.tB.series, 'N*m');
tF = col(g.tF.series, 'N*m');
x = col(g.x_backlash.series, 'm');
f = col(g.f_hardstop.series, 'N');
T = nan(size(t));
if g.hasChild('temperature')
    T = col(g.temperature.series, 'K');
end
dw = nan(size(t)); dt = nan(size(t));
if g.hasChild('damperB')
    dw = col(g.damperB.w.series, 'rad/s');
    dt = col(g.damperB.t.series, 'N*m');
end
cols = [t, wB, wF, tB, tF, x, f, T, dw, dt];
close_system(model, 0);
end

function p = ports(model, name)
p = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function text = gear_ratio_text()
text = getappdata(0, 'backlash_ratio');
if isempty(text), text = '2'; end
end

function text = gear_direction_text()
text = getappdata(0, 'backlash_direction');
if isempty(text), text = 'opposite'; end
end
