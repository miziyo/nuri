function model = simscape_gears_backlash(output_folder, build_name, only)
% 작업 051b: Simscape Driveline Simple Gear 백래시의 시험 모델을 풀어 CSV로 쓴다.
% 사용: simscape_gears_backlash()              -> benchmarks/data/simscape_gears_backlash_<이름>.csv
%       simscape_gears_backlash(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_gears_backlash([], 'BL1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
%       simscape_gears_backlash(output_folder, [], {'BL4'}) -> 고른 모델만 푼다
% 모델 (prototypes/051b-gears/models.jl과 같은 블록, 같은 매개변수):
%   바깥 포트마다 관성 (kg m^2, 처음 속도 0), 기준으로 가는 감쇠, 토크 bias + amp sin(w t).
%   Simple Gear 하나에 백래시를 켠다. 처음 백래시 위치는 0 (가운데)이다.
%   BL1 일정 효율 + smooth, BL2 손실 없음 + fulldamped, BL3 온도 효율 + fullundamped (열 포트),
%   BL4 일정 효율 + modechart, BL5 온도 효율 + modechart (열 포트, tau), BL6 부하 의존 + fulldamped,
%   BL7 부하 의존 + smooth, BL8 부하 의존 + modechart, BL9 온도·부하 효율 + fulldamped (열 포트),
%   BL10 온도 효율 + smooth (열 포트).
%   BL5 (열)과 BL8 (튐 충돌의 분기)은 Simscape 결함 (prototypes/051b-gears/notes.md 5, 10, 14절) 때문에
%   독립 기준해로만 판정한다. 이 CSV는 결함 재현판 확인용이다.
%   열 포트가 있는 모델은 H를 열저항 2 K/W로 295 K 온도 원천에 잇는다. 부품 열 질량 2 J/K, 처음 299 K.
%   출력: 바깥 포트의 속도 (B, F), 열 포트 모델은 끝에 H의 온도 [K].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 4 s, 기록 시각 201개.

model = '';
names = {'BL1', 'BL2', 'BL3', 'BL4', 'BL5', 'BL6', 'BL7', 'BL8', 'BL9', 'BL10'};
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
    try
        out = sim(model);
        data = [out.tout(:), out.yout];
        file_id = fopen(fullfile(output_folder, ['simscape_gears_backlash_' name '.csv']), 'w');
        fprintf(file_id, '%s\n', header);
        fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
        fclose(file_id);
        fprintf('%s done\n', name);
    catch err
        fprintf('%s FAILED: %s\n', name, strtok(err.message, newline));
    end
    close_system(model, 0);
end
end

function [model, header] = build_case(name)
model = ['gears_backlash_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
link(model, ports(model, 'Solver').RConn(1), ports(model, 'Ref').LConn(1));
gl = 'sdl.enum.gear_efficiencies_load.';
hs = 'simscape.enum.hardstop.';
opposite = 'sdl.enum.shaftOutputDirection.opposite';
same = 'sdl.enum.shaftOutputDirection.same';
tlu = '[280 300 320 340]';
matrix = '[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]';
% 부품 블록의 처음 온도는 temperature_specify = on, priority High가 있어야 적용된다 (050 notes.md 5절).
thermal_part = {'thermal_mass', '2', 'temperature_specify', 'on', 'temperature_priority', 'High', 'temperature', '299'};
% 백래시 공통: 처음 위치 0 (가운데)을 높은 우선순위로 준다.
backlash_start = {'enable_backlash', 'true', 'x_backlash_specify', 'on', 'x_backlash_priority', 'High', ...
    'x_backlash', '0', 'x_backlash_unit', 'mm'};
% ext 행: 포트 이름, 관성, 감쇠, bias, amp, w [rad/s]
switch name
    case 'BL1'
        params = {'ratio', '2', 'rotation_direction', opposite, 'friction_model', [gl 'constant'], ...
            'efficiency', '0.85', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', 'hardstop_model', [hs 'smooth'], ...
            'backlash_distance', '0.5', 'backlash_distance_unit', 'mm', 'r_base', '0.05', ...
            'transition', '0.05', 'transition_unit', 'mm', 'backlash_stiffness', '1e5', 'backlash_damping', '100'};
        ext = {'B', 0.01, 0, 0, 1, 3; 'F', 0.05, 0.2, -0.3, 0.3, 2};
    case 'BL2'
        params = {'ratio', '3', 'rotation_direction', same, 'friction_model', [gl 'off'], ...
            'mu_visc', '[0 0]', 'hardstop_model', [hs 'fulldamped'], ...
            'backlash_distance', '1', 'backlash_distance_unit', 'mm', 'r_base', '0.04', ...
            'backlash_stiffness', '2e5', 'backlash_damping', '200'};
        ext = {'B', 0.02, 0, 0, 1.5, 2.5; 'F', 0.1, 0.1, 0, 2, 1.7};
    case 'BL3'
        params = [{'ratio', '2', 'rotation_direction', opposite, 'friction_model', [gl 'temperature'], ...
            'temperature_TLU', tlu, 'efficiency_TLU', '[0.95 0.9 0.85 0.8]', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', ...
            'hardstop_model', [hs 'fullundamped'], 'backlash_distance', '0.5', 'backlash_distance_unit', 'mm', ...
            'r_base', '0.05', 'backlash_stiffness', '1e5', 'backlash_damping', '100'}, thermal_part];
        ext = {'B', 0.01, 0, 0, 2, 3; 'F', 0.05, 0.2, -0.5, 0.5, 2};
    case 'BL4'
        params = {'ratio', '2', 'rotation_direction', same, 'friction_model', [gl 'constant'], ...
            'efficiency', '0.8', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', 'hardstop_model', [hs 'modechart'], ...
            'backlash_distance', '0.5', 'backlash_distance_unit', 'mm', 'r_base', '0.05', ...
            'coeff_rest', '0.6', 'v_tol', '1e-3', 'f_tol', '1e-3'};
        ext = {'B', 0.01, 0, 0, 1, 3; 'F', 0.05, 0.2, -0.3, 0.3, 2};
    case 'BL5'
        params = [{'ratio', '3', 'rotation_direction', opposite, 'friction_model', [gl 'temperature'], ...
            'temperature_TLU', tlu, 'efficiency_TLU', '[0.95 0.9 0.85 0.8]', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', ...
            'hardstop_model', [hs 'modechart'], 'backlash_distance', '1', 'backlash_distance_unit', 'mm', ...
            'r_base', '0.04', 'coeff_rest', '0.5', 'v_tol', '1e-3', 'f_tol', '1e-3', 'tau', '0.2'}, thermal_part];
        ext = {'B', 0.01, 0, 0, 2, 3; 'F', 0.05, 0.2, -0.5, 0.5, 2};
    case 'BL6'
        params = {'ratio', '3', 'rotation_direction', opposite, 'friction_model', [gl 'loadDependent'], ...
            'T_noload', '0.05', 'T_nom', '5', 'efficiency_nom', '0.85', 'w_thr', '0.05', 'mu_visc', '[0.01 0.02]', ...
            'hardstop_model', [hs 'fulldamped'], 'backlash_distance', '0.5', 'backlash_distance_unit', 'mm', ...
            'r_base', '0.05', 'backlash_stiffness', '1e5', 'backlash_damping', '100'};
        ext = {'B', 0.01, 0, 0, 2, 3; 'F', 0.05, 0.2, -0.5, 0.3, 2};
    case 'BL7'
        params = {'ratio', '2', 'rotation_direction', same, 'friction_model', [gl 'loadDependent'], ...
            'T_noload', '0.1', 'T_nom', '3', 'efficiency_nom', '0.8', 'w_thr', '0.1', 'mu_visc', '[0 0]', ...
            'hardstop_model', [hs 'smooth'], 'backlash_distance', '1', 'backlash_distance_unit', 'mm', ...
            'r_base', '0.04', 'transition', '0.1', 'transition_unit', 'mm', 'backlash_stiffness', '2e5', 'backlash_damping', '200'};
        ext = {'B', 0.02, 0, 0, 1.5, 2.5; 'F', 0.1, 0.1, 0, 2, 1.7};
    case 'BL8'
        params = {'ratio', '2', 'rotation_direction', opposite, 'friction_model', [gl 'loadDependent'], ...
            'T_noload', '0.05', 'T_nom', '5', 'efficiency_nom', '0.85', 'w_thr', '0.05', 'mu_visc', '[0.01 0.02]', ...
            'hardstop_model', [hs 'modechart'], 'backlash_distance', '0.5', 'backlash_distance_unit', 'mm', ...
            'r_base', '0.05', 'coeff_rest', '0.55', 'v_tol', '1e-3', 'f_tol', '1e-3'};
        ext = {'B', 0.01, 0, 0, 1, 3; 'F', 0.05, 0.2, -0.3, 0.3, 2};
    case 'BL9'
        params = [{'ratio', '2', 'rotation_direction', opposite, 'friction_model', [gl 'temperatureLoad'], ...
            'temperature_TLU', tlu, 'load_TLU', '[0.5 2 5]', 'efficiency_TLU2', matrix, 'w_thr', '0.1', ...
            'mu_visc', '[0.01 0.02]', 'hardstop_model', [hs 'fulldamped'], 'backlash_distance', '0.5', ...
            'backlash_distance_unit', 'mm', 'r_base', '0.05', 'backlash_stiffness', '1e5', 'backlash_damping', '100'}, thermal_part];
        ext = {'B', 0.01, 0, 0, 3, 3; 'F', 0.05, 0.2, -1, 0.5, 2};
    case 'BL10'
        params = [{'ratio', '2', 'rotation_direction', same, 'friction_model', [gl 'temperature'], ...
            'temperature_TLU', tlu, 'efficiency_TLU', '[0.95 0.9 0.85 0.8]', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', ...
            'hardstop_model', [hs 'smooth'], 'backlash_distance', '0.8', 'backlash_distance_unit', 'mm', 'r_base', '0.05', ...
            'transition', '0.1', 'transition_unit', 'mm', 'backlash_stiffness', '1e5', 'backlash_damping', '100'}, thermal_part];
        ext = {'B', 0.01, 0, 0, 2, 3; 'F', 0.05, 0.2, -0.4, 0.4, 2};
    otherwise
        error('unknown model %s', name);
end
add_block('sdl_lib/Gears/Simple Gear', [model '/G'], backlash_start{:}, params{:});
g = ports(model, 'G');
port = struct('B', g.LConn(1), 'F', g.RConn(1));
heat_port = [];
if numel(g.LConn) > 1
    heat_port = g.LConn(end);
end
header = 't_s,w_b,w_f';
for n = 1:size(ext, 1)
    [label, J, b, bias, amp, w] = ext{n, :};
    add_external(model, label, port.(label), J, b, bias, amp, w, n);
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

% 바깥 마디 하나: 관성, 기준으로 가는 감쇠, 토크 원천, 속도 센서.
function add_external(model, label, node, J, b, bias, amp, w, k)
ref = ports(model, 'Ref').LConn(1);
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/J' label], 'inertia', num2str(J, 17));
link(model, ports(model, ['J' label]).LConn(1), node);
if b > 0
    add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', [model '/B' label], 'D', num2str(b, 17));
    link(model, ports(model, ['B' label]).LConn(1), node);
    link(model, ports(model, ['B' label]).RConn(1), ref);
end
if bias ~= 0 || amp ~= 0
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/Tau' label], 'amplitude', num2str(amp, 17), ...
        'amplitude_unit', 'N*m', 'bias', num2str(bias, 17), 'bias_unit', 'N*m', 'frequency_SI', num2str(w/(2*pi), 17), 'phase', '0');
    add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src' label]);
    link(model, ports(model, ['Tau' label]).RConn(1), ports(model, ['Src' label]).RConn(1));
    link(model, ports(model, ['Src' label]).LConn(1), node);
    link(model, ports(model, ['Src' label]).RConn(2), ref);
end
add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/W' label]);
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
