function model = simscape_gears(output_folder, build_name, only)
% 작업 051: Simscape Driveline 기어 손실 블록의 시험 모델 16개를 풀어 CSV로 쓴다.
% 사용: simscape_gears()              -> benchmarks/data/simscape_gears_<이름>.csv
%       simscape_gears(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_gears([], 'SG1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
%       simscape_gears(output_folder, [], {'WG2'}) -> 고른 모델만 푼다
% 모델 (prototypes/051-gears/models.jl과 같은 블록, 같은 매개변수):
%   바깥 포트마다 관성 (회전 kg m^2, 직선 kg, 처음 속도 0), 기준으로 가는 감쇠, 토크·힘 bias + amp sin(w t).
%   SG1 Simple Gear 일정 효율, RP1 Rack & Pinion 온도 의존, RP2 Rack & Pinion 이 수 매개변수 + 음의 방향, WG1 Worm Gear 기하 매개변수 (왼나사),
%   WG2 Worm Gear 효율 직접 (음의 역효율, 자기 잠김), LS1 Leadscrew 온도 의존, CD1 Cycloidal 링 고정,
%   CD2 Cycloidal 링 회전 온도 의존, HD1 Harmonic 링 고정, HD2 Harmonic 링 회전 온도 의존, HD3·HD4 Harmonic 관성 옵션 (링 고정·회전),
%   BV1 Sun-Planet Bevel (Right), SW1 Sun-Planet Worm Gear, DF1 Differential 일정 효율 + 관성, DF2 Differential 온도 의존 (Left).
%   온도 의존 모델은 열 포트 H를 열저항 2 K/W로 295 K 온도 원천에 잇는다.
%   출력: 바깥 포트의 속도 (ext 순서), 온도 의존 모델은 끝에 H의 온도 [K].
% 포트 배치 (prototypes/051-gears/notes.md 2절): 열 포트 H는 LConn의 끝이다. 단 링 회전 Cycloidal은 LConn (B, H, R).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 4 s, 기록 시각 201개.

model = '';
names = {'SG1', 'RP1', 'RP2', 'WG1', 'WG2', 'LS1', 'CD1', 'CD2', 'HD1', 'HD2', 'HD3', 'HD4', 'BV1', 'SW1', 'DF1', 'DF2'};
if nargin >= 3
    names = only;
elseif nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    name = names{k};
    [model, header] = build_case(name);
    set_param(model, 'StopTime', '4', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 4, 201)', 'SaveFormat', 'Array');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_gears_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', header);
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, header] = build_case(name)
model = ['gears_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/RefT']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'Ref').LConn(1));
gf = 'sdl.enum.gear_friction.';
gl = 'sdl.enum.gear_efficiencies_load.';
tlu = '[280 300 320 340]';
% 부품 블록의 처음 온도는 temperature_specify = on, priority High가 있어야 적용된다 (050 notes.md 5절).
t0_part = {'temperature_specify', 'on', 'temperature_priority', 'High', 'temperature', '299'};
% ext 행: 포트 이름, 분야 ('r' 회전 / 't' 직선), 관성·질량, 감쇠, bias, amp, w [rad/s]
% left, right: 포트 이름 (LConn 순서, RConn 순서). left에 'H'가 없으면 열 포트는 LConn의 끝.
switch name
    case 'SG1'
        block = 'Simple Gear';
        params = {'ratio', '3', 'rotation_direction', 'sdl.enum.shaftOutputDirection.opposite', ...
            'friction_model', [gl 'constant'], 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.01, 0, 0, 2, 3; 'F', 'r', 0.05, 0.2, -0.5, 0.3, 2};
    case 'RP1'
        block = sprintf('Rotational-\nTranslational/Rack & Pinion');
        params = [{'param', 'sdl.enum.rackPinionParameters.radius', 'radius', '50', 'radius_unit', 'mm', ...
            'friction_model', [gf 'thermal'], 'temperature_TLU', tlu, 'efficiency_TLU', '[0.95 0.9 0.85 0.8]', ...
            'pwr_thr', '0.5', 'mu_visc_P', '0.01', 'mu_visc_R', '0.5', 'thermal_mass', '2'}, t0_part];
        left = {'P'}; right = {'R'};
        ext = {'P', 'r', 0.01, 0, 0, 4, 3; 'R', 't', 2, 5, -10, 0, 0};
    case 'WG1'
        block = 'Worm Gear';
        params = {'ratio', '10', 'thread_type', 'sdl.enum.handedness.left', 'friction_model', [gf 'constant'], ...
            'friction_parameterization', 'sdl.enum.efficiency_geometry.geometry', 'pr_ang', '17.5', 'lead_ang', '20', ...
            'fr_coeff', '0.08', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.05]'};
        left = {'W'}; right = {'G'};
        ext = {'W', 'r', 0.002, 0, 0, 0.5, 4; 'G', 'r', 0.1, 0.5, -1, 0, 0};
    case 'WG2'
        block = 'Worm Gear';
        params = {'ratio', '8', 'thread_type', 'sdl.enum.handedness.right', 'friction_model', [gf 'constant'], ...
            'friction_parameterization', 'sdl.enum.efficiency_geometry.efficiencies', 'eff_wg', '0.7', 'eff_gw', '-0.2', ...
            'pwr_thr', '0.5', 'mu_visc', '[0 0]'};
        left = {'W'}; right = {'G'};
        ext = {'W', 'r', 0.002, 0.01, 0, 0.2, 3; 'G', 'r', 0.1, 0.2, 0, 1.5, 2};
    case 'LS1'
        block = sprintf('Rotational-\nTranslational/Leadscrew');
        params = [{'Lead', '0.01', 'helix_type', 'sdl.enum.handedness.right', 'friction_model', [gf 'thermal'], ...
            'temperature_TLU', tlu, 'efficiency_sn_TLU', '[0.8 0.75 0.7 0.65]', 'efficiency_ns_TLU', '[0.5 0.45 0.4 0.35]', ...
            'pwr_thr', '0.5', 'mu_visc', '0.001', 'thermal_mass', '2'}, t0_part];
        left = {'S'}; right = {'N'};
        ext = {'S', 'r', 0.001, 0, 0, 0.5, 3; 'N', 't', 5, 50, -50, 0, 0};
    case 'CD1'
        block = 'Cycloidal Drive';
        params = {'n_cycloid', '20', 'n_ring', '24', 'friction_model', [gf 'constant'], 'eff_BF', '0.9', 'eff_FB', '0.3', 'pwr_thr', '0.5'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.002, 0, 0, 1, 3; 'F', 'r', 0.1, 0.5, -1, 2, 1};
    case 'CD2'
        block = 'Cycloidal Drive';
        params = [{'model_ring_rotation', 'true', 'n_cycloid', '20', 'n_ring', '24', 'friction_model', [gf 'thermal'], ...
            'temperature_TLU', tlu, 'efficiency_BF_TLU', '[0.95 0.9 0.85 0.8]', 'efficiency_FB_TLU', '[0.4 0.35 0.3 0.25]', ...
            'pwr_thr', '0.5', 'thermal_mass', '1'}, t0_part];
        left = {'B', 'H', 'R'}; right = {'F'};
        ext = {'B', 'r', 0.002, 0, 0, 2, 3; 'R', 'r', 0.05, 0.3, 0, 0, 0; 'F', 'r', 0.1, 0.5, -1, 0, 0};
    case 'HD1'
        block = 'Harmonic Drive';
        params = {'n_ellipse', '100', 'n_circle', '102', 'friction_model', [gl 'constant'], 'efficiency', '0.85', ...
            'pwr_thr', '0.5', 'mu_visc', '[0.001 0.01]'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.0011, 0, 0, 0.2, 5; 'F', 'r', 0.5005, 2, -5, 0, 0};
    case 'HD2'
        block = 'Harmonic Drive';
        params = {'model_circular_spline_rotation', 'true', 'n_ellipse', '100', 'n_circle', '102', ...
            'friction_model_cs_rotate', [gf 'thermal'], 'temperature_TLU', tlu, ...
            'efficiency_wf_TLU', '[0.95 0.9 0.85 0.8]', 'efficiency_rf_TLU', '[0.97 0.94 0.9 0.85]', ...
            'pwr_thr_wrfr', '[0.5 0.5]', 'mu_visc', '[0.001 0.002]', 'thermal_mass', '2', 'T_init', '299'};
        left = {'B'}; right = {'F', 'C'};
        ext = {'B', 'r', 0.001, 0, 0, 0.3, 5; 'F', 'r', 0.5, 2, -5, 0, 0; 'C', 'r', 0.2, 3, 0, 0, 0};
    case 'HD3'
        block = 'Harmonic Drive';
        params = {'n_ellipse', '100', 'n_circle', '102', 'friction_model', [gl 'constant'], 'efficiency', '0.9', ...
            'pwr_thr', '0.5', 'model_inertia', 'true', 'wave_generator_inertia', '0.002', 'flexspline_inertia', '0.03'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.001, 0, 0, 0.3, 5; 'F', 'r', 0.2, 1, -2, 0, 0};
    case 'HD4'
        block = 'Harmonic Drive';
        params = {'model_circular_spline_rotation', 'true', 'n_ellipse', '100', 'n_circle', '102', ...
            'friction_model_cs_rotate', [gf 'constant'], 'efficiency_wffr', '[0.95 0.97]', 'pwr_thr_wrfr', '[0.5 0.5]', ...
            'model_inertia', 'true', 'wave_generator_inertia', '0.002', 'flexspline_inertia', '0.03', 'ring_inertia', '0.05'};
        left = {'B'}; right = {'F', 'C'};
        ext = {'B', 'r', 0.001, 0, 0, 0.3, 5; 'F', 'r', 0.5, 2, -5, 0, 0; 'C', 'r', 0.2, 3, 0, 0, 0};
    case 'RP2'
        block = sprintf('Rotational-\nTranslational/Rack & Pinion');
        params = {'param', 'sdl.enum.rackPinionParameters.tooth', 'n_teeth', '20', 'x_tooth', '5', ...
            'rack_direction_sign', 'sdl.enum.pinionDirection.negative', 'friction_model', [gf 'constant'], 'efficiency', '0.85', ...
            'pwr_thr', '0.3', 'mu_visc_P', '0.01', 'mu_visc_R', '0.5'};
        left = {'P'}; right = {'R'};
        ext = {'P', 'r', 0.01, 0, 0, 2, 3; 'R', 't', 1, 2, -5, 0, 0};
    case 'BV1'
        block = sprintf('Planetary\nSubcomponents/Sun-Planet Bevel');
        params = {'ratio', '1.5', 'assembly_orientation', 'sdl.enum.sun_planet_bevel_orientation.right', ...
            'friction_model', [gf 'constant'], 'efficiency', '0.9', 'pwr_thr', '0.5', 'mu_visc', '0.01'};
        left = {'C'}; right = {'P', 'S'};
        ext = {'C', 'r', 0.05, 0.2, 0, 0, 0; 'P', 'r', 0.002, 0.01, 0, 0, 0; 'S', 'r', 0.01, 0, 0, 2, 3};
    case 'SW1'
        block = sprintf('Planetary\nSubcomponents/Sun-Planet Worm Gear');
        params = {'ratio', '10', 'thread_type', 'sdl.enum.handedness.right', 'friction_model', [gf 'constant'], ...
            'friction_parameterization', 'sdl.enum.efficiency_geometry.efficiencies', 'eff_wg', '0.8', 'eff_gw', '0.5', ...
            'pwr_thr', '0.5', 'mu_visc', '[0.01 0.005]'};
        left = {'C'}; right = {'W', 'S'};
        ext = {'C', 'r', 0.05, 0.2, 0, 0, 0; 'W', 'r', 0.001, 0, 0, 0.3, 3; 'S', 'r', 0.02, 0.1, -0.5, 0, 0};
    case 'DF1'
        block = 'Differential';
        params = {'driveshaft_location', 'sdl.enum.differential_orientation.right', 'cd_ratio', '4', ...
            'friction_model', [gf 'constant'], 'efficiency', '[0.85 0.92]', 'pwr_thr', '[0.5 0.5]', 'mu_visc', '[0.01 0.02]', ...
            'model_inertia', 'true', 'sun_inertia', '0.001', 'sun_radius', '0.05', 'carrier_inertia', '0.002', ...
            'planet_inertia', '1e-4', 'planet_mass', '0.2'};
        left = {'D'}; right = {'S1', 'S2'};
        ext = {'D', 'r', 0.01, 0, 0, 5, 2; 'S1', 'r', 0.5, 1, 0, 0, 0; 'S2', 'r', 0.5, 2, -1, 0, 0};
    case 'DF2'
        block = 'Differential';
        params = {'driveshaft_location', 'sdl.enum.differential_orientation.left', 'cd_ratio', '4', ...
            'friction_model', [gf 'thermal'], 'temperature_TLU', tlu, 'efficiency_ss_TLU', '[0.95 0.9 0.85 0.8]', ...
            'efficiency_cd_TLU', '[0.97 0.94 0.9 0.85]', 'pwr_thr', '[0.5 0.5]', 'mu_visc', '[0.01 0.02]', ...
            'thermal_mass', '4', 'T_init', '299'};
        left = {'D'}; right = {'S1', 'S2'};
        ext = {'D', 'r', 0.01, 0, 0, 5, 2; 'S1', 'r', 0.5, 1, 0, 0, 0; 'S2', 'r', 0.5, 2, -1, 0, 0};
end
add_block(['sdl_lib/Gears/' block], [model '/G'], params{:});
g = ports(model, 'G');
port = struct();
heat_port = [];
for k = 1:numel(left)
    if strcmp(left{k}, 'H')
        heat_port = g.LConn(k);
    else
        port.(left{k}) = g.LConn(k);
    end
end
for k = 1:numel(right)
    port.(right{k}) = g.RConn(k);
end
if numel(g.LConn) > numel(left)
    heat_port = g.LConn(end);
end
header = 't_s';
for n = 1:size(ext, 1)
    header = [header ',w_' lower(ext{n, 1})]; %#ok<AGROW>
end
for n = 1:size(ext, 1)
    [label, domain, J, b, bias, amp, w] = ext{n, :};
    node = port.(label);
    add_external(model, label, domain, node, J, b, bias, amp, w, n);
end
if ~isempty(heat_port)
    % 열 포트 H -> 열저항 2 K/W -> 온도 원천 295 K. 온도 센서로 H의 온도를 기록한다.
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Resistance', [model '/Rth'], 'resistance', '2');
    add_block('fl_lib/Thermal/Thermal Sources/Ideal Temperature Source', [model '/Tamb']);
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/Tval'], 'constant', '295', 'constant_unit', 'K');
    add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', [model '/Tref']);
    add_block('fl_lib/Thermal/Thermal Sensors/Ideal Temperature Sensor', [model '/Tsens']);
    link(model, heat_port, ports(model, 'Rth').LConn(1));
    link(model, ports(model, 'Rth').RConn(1), ports(model, 'Tamb').LConn(1));
    link(model, ports(model, 'Tval').RConn(1), ports(model, 'Tamb').RConn(1));
    link(model, ports(model, 'Tamb').RConn(2), ports(model, 'Tref').LConn(1));
    link(model, ports(model, 'Tsens').LConn(1), heat_port);
    link(model, ports(model, 'Tsens').RConn(1), ports(model, 'Tref').LConn(1));
    add_output(model, ports(model, 'Tsens').RConn(2), size(ext, 1) + 1);
    header = [header ',temperature_k'];
end
end

% 바깥 마디 하나: 관성·질량, 기준으로 가는 감쇠, 토크·힘 원천, 속도 센서.
function add_external(model, label, domain, node, J, b, bias, amp, w, k)
if domain == 'r'
    ref = ports(model, 'Ref').LConn(1);
    add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J' label], 'inertia', num2str(J, 17));
    damper = 'fl_lib/Mechanical/Rotational Elements/Rotational Damper';
    source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
    sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
    unit = 'N*m';
else
    ref = ports(model, 'RefT').LConn(1);
    add_block('fl_lib/Mechanical/Translational Elements/Mass', [model '/J' label], 'mass', num2str(J, 17));
    damper = 'fl_lib/Mechanical/Translational Elements/Translational Damper';
    source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source';
    sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor');
    unit = 'N';
end
link(model, ports(model, ['J' label]).LConn(1), node);
if b > 0
    add_block(damper, [model '/B' label], 'D', num2str(b, 17));
    link(model, ports(model, ['B' label]).LConn(1), node);
    link(model, ports(model, ['B' label]).RConn(1), ref);
end
if bias ~= 0 || amp ~= 0
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/Tau' label], 'amplitude', num2str(amp, 17), ...
        'amplitude_unit', unit, 'bias', num2str(bias, 17), 'bias_unit', unit, 'frequency_SI', num2str(w/(2*pi), 17), 'phase', '0');
    add_block(source, [model '/Src' label]);
    link(model, ports(model, ['Tau' label]).RConn(1), ports(model, ['Src' label]).RConn(1));
    link(model, ports(model, ['Src' label]).LConn(1), node);
    link(model, ports(model, ['Src' label]).RConn(2), ref);
end
add_block(sensor, [model '/W' label]);
link(model, ports(model, ['W' label]).LConn(1), node);
link(model, ports(model, ['W' label]).RConn(1), ref);
add_output(model, ports(model, ['W' label]).RConn(2), k);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
