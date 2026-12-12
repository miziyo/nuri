function backlash_equiv(output_folder, cases, losses, rtol, maxstep)
% 051b 시험: Simple Gear 백래시가 "백래시 없는 Simple Gear + B 쪽 반지름 r_base의 직선 Hard Stop"과 같은지 본다.
% 모델 A: 토크 원천 → J_B → Simple Gear (백래시) → J_F (+ 감쇠기).
% 모델 B: 토크 원천 → J_B → 바퀴 (r_base) → Translational Hard Stop (±d/2) → 바퀴 (r_base) → Simple Gear (백래시 없음) → J_F.
% 경우: Hard Stop 모델 4개 × 손실 (없음, 일정 효율). CSV 열: t, ω_B, ω_F (A), ω_B, ω_F (B).
if nargin < 2, cases = {'smooth', 'fullundamped', 'fulldamped', 'modechart'}; end
if nargin < 3, losses = {'off', 'constant'}; end
if nargin < 4, rtol = 1e-9; end
setappdata(0, 'backlash_rtol', rtol);
if nargin < 5, maxstep = 1e-3; end
setappdata(0, 'backlash_maxstep', maxstep);
for i = 1:numel(cases)
    for j = 1:numel(losses)
        name = sprintf('%s_%s', cases{i}, losses{j});
        a = run_model(cases{i}, losses{j}, true);
        b = run_model(cases{i}, losses{j}, false);
        t = linspace(0, 2, 2001)';
        cols = [t, interp1(a.t, a.wB, t), interp1(a.t, a.wF, t), interp1(b.t, b.wB, t), interp1(b.t, b.wF, t)];
        writematrix(cols, fullfile(output_folder, ['equiv_' name '.csv']));
        dB = max(abs(cols(:, 2) - cols(:, 4))); dF = max(abs(cols(:, 3) - cols(:, 5)));
        [~, imax] = max(abs(cols(:, 3) - cols(:, 5)));
        fprintf('  worst dwF at t = %.4f\n', t(imax));
        fprintf('%-24s max|dwB| %.3e max|dwF| %.3e  max|wF| %.3e  A x_backlash range [%.4g, %.4g] mm\n', ...
            name, dB, dF, max(abs(cols(:, 3))), a.xmin * 1e3, a.xmax * 1e3);
    end
end
end

function r = run_model(hardstop, loss, use_block_backlash)
model = 'backlash_equiv_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
d_mm = 1;          % 선형 백래시 [mm]
r_base = 0.1;      % B 기어 반지름 [m]
pwr_threshold = getappdata(0, 'backlash_pwr');
if isempty(pwr_threshold), pwr_threshold = 0.001; end
k = 1e6; c = 1e3; transition_mm = 0.1; e = 0.7; v_tol = 1e-3; f_tol = 1e-3;
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/RefR']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/RefT']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'RefR').LConn(1));
% 토크 원천 T = sin(2π t) + 0.3 [N·m]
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
params = {'ratio', gear_ratio_text(), 'rotation_direction', ['sdl.enum.shaftOutputDirection.' gear_direction_text()], ...
    'friction_model', ['sdl.enum.gear_efficiencies_load.' loss], 'efficiency', '0.8', 'pwr_thr', num2str(pwr_threshold)};
if use_block_backlash
    params = [params, {'enable_backlash', 'true', 'hardstop_model', ['simscape.enum.hardstop.' hardstop], ...
        'backlash_distance', num2str(d_mm), 'backlash_distance_unit', 'mm', 'r_base', num2str(r_base), ...
        'transition', num2str(transition_mm), 'transition_unit', 'mm', 'backlash_stiffness', num2str(k), ...
        'backlash_damping', num2str(c), 'coeff_rest', num2str(e), 'v_tol', num2str(v_tol), 'f_tol', num2str(f_tol)}];
end
add_block('sdl_lib/Gears/Simple Gear', [model '/G'], params{:});
gp = ports(model, 'G');
side = getappdata(0, 'backlash_side');
if isempty(side), side = 'B'; end
if use_block_backlash || side == 'B'
    link(model, gp.RConn(1), ports(model, 'JF').LConn(1));
end
if use_block_backlash
    link(model, ports(model, 'JB').LConn(1), gp.LConn(1));
else
    r_wheel = r_base;
    if side == 'F', r_wheel = 2 * r_base; end
    add_block('fl_lib/Mechanical/Mechanisms/Wheel and Axle', [model '/W1'], 'R', num2str(r_wheel));
    add_block('fl_lib/Mechanical/Mechanisms/Wheel and Axle', [model '/W2'], 'R', num2str(r_wheel));
    add_block('fl_lib/Mechanical/Translational Elements/Translational Hard Stop', [model '/HS'], ...
        'model', ['simscape.enum.hardstop.' hardstop], 'upper_bnd', num2str(d_mm / 2), 'upper_bnd_unit', 'mm', ...
        'lower_bnd', num2str(-d_mm / 2), 'lower_bnd_unit', 'mm', 'stiff_up', num2str(k), 'stiff_low', num2str(k), ...
        'D_up', num2str(c), 'D_low', num2str(c), 'transition', num2str(transition_mm), 'transition_unit', 'mm', ...
        'coeff_rest', num2str(e), 'v_tol', num2str(v_tol), 'f_tol', num2str(f_tol));
    w1 = ports(model, 'W1'); w2 = ports(model, 'W2'); hs = ports(model, 'HS');
    if side == 'B'
        link(model, ports(model, 'JB').LConn(1), w1.LConn(1));
        link(model, w2.LConn(1), gp.LConn(1));
    else
        link(model, ports(model, 'JB').LConn(1), gp.LConn(1));
        link(model, gp.RConn(1), w1.LConn(1));
        link(model, w2.LConn(1), ports(model, 'JF').LConn(1));
    end
    link(model, w1.RConn(1), hs.LConn(1));
    link(model, hs.RConn(1), w2.RConn(1));
end
set_param(model, 'StopTime', '2', 'SolverName', 'ode15s', 'RelTol', num2str(getappdata(0, 'backlash_rtol')), 'AbsTol', '1e-13', ...
    'MaxStep', num2str(getappdata(0, 'backlash_maxstep')), 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off');
set_param([model '/Solver'], 'UseLocalSolver', 'off');
warning_state = warning('off', 'all');
out = sim(model);
warning(warning_state);
wB = out.simlog.JB.w.series; wF = out.simlog.JF.w.series;
r.t = wB.time; r.wB = wB.values('rad/s'); r.wF = interp1(wF.time, wF.values('rad/s'), r.t);
r.xmin = NaN; r.xmax = NaN;
if use_block_backlash && ~isempty(getappdata(0, 'backlash_dump'))
    assignin('base', 'backlash_out', out);
end
if use_block_backlash
    try
        x = out.simlog.G.x_backlash.series.values('m');
        r.xmin = min(x); r.xmax = max(x);
    catch err
        fprintf('x_backlash log: %s\n', err.message);
        ids = out.simlog.G.childIds; fprintf('G children: %s\n', strjoin(ids, ' '));
    end
end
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
