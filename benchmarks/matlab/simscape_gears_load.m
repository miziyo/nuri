function model = simscape_gears_load(output_folder, build_name, only)
% 작업 051a: Simscape Driveline 부하 의존 효율과 가변 효율 기어의 시험 모델 7개를 풀어 CSV로 쓴다.
% 사용: simscape_gears_load()              -> benchmarks/data/simscape_gears_load_<이름>.csv
%       simscape_gears_load(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_gears_load([], 'SL1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
%       simscape_gears_load(output_folder, [], {'VE1'}) -> 고른 모델만 푼다
% 모델 (prototypes/051a-gears/models.jl과 같은 블록, 같은 매개변수):
%   바깥 포트마다 관성 (kg m^2, 처음 속도 0), 기준으로 가는 감쇠, 토크 bias + amp sin(w t).
%   SL1, SL2 Simple Gear 부하 의존 효율 (SL2는 두 원천이 순수 사인이라 속도와 맞물림 토크가 0에서 시작한다),
%   ST1 Simple Gear 온도·부하 의존 효율, HL1 Harmonic Drive 부하 의존 효율, HT1 Harmonic Drive 온도·부하 의존 효율,
%   VE1 Simple Gear with Variable Efficiency (효율 신호가 위아래로 잘린다), VE2 같은 블록 + 열 포트.
%   열 포트가 있는 모델은 H를 열저항 2 K/W로 295 K 온도 원천에 잇는다.
%   효율 신호 E는 PS Sine Wave (bias + amp sin(w t), 무차원)다.
%   출력: 바깥 포트의 속도 (ext 순서), 열 포트 모델은 끝에 H의 온도 [K].
% 포트 배치 (prototypes/051a-gears/notes.md 3절): Variable Efficiency는 LConn (E, B), RConn (F), 열 포트는 LConn의 끝.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 4 s, 기록 시각 201개.

model = '';
names = {'SL1', 'SL2', 'ST1', 'HL1', 'HT1', 'VE1', 'VE2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_gears_load_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', header);
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, header] = build_case(name)
model = ['gears_load_' name];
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
gl = 'sdl.enum.gear_efficiencies_load.';
tlu = '[280 300 320 340]';
matrix = '[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]';
% 부품 블록의 처음 온도는 temperature_specify = on, priority High가 있어야 적용된다 (050 notes.md 5절).
t0_part = {'temperature_specify', 'on', 'temperature_priority', 'High', 'temperature', '299'};
% ext 행: 포트 이름, 분야 ('r' 회전), 관성, 감쇠, bias, amp, w [rad/s]
% left, right: 포트 이름 (LConn 순서, RConn 순서). left에 'H'가 없으면 열 포트는 LConn의 끝.
% signal: 효율 신호 E의 {bias, amp, w}. 비어 있으면 신호 포트가 없다.
signal = {};
switch name
    case 'SL1'
        block = 'Simple Gear';
        params = {'ratio', '3', 'rotation_direction', 'sdl.enum.shaftOutputDirection.opposite', ...
            'friction_model', [gl 'loadDependent'], 'T_noload', '0.05', 'T_nom', '5', 'efficiency_nom', '0.85', ...
            'w_thr', '0.05', 'mu_visc', '[0.01 0.02]'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.01, 0, 0, 2, 3; 'F', 'r', 0.05, 0.2, -0.5, 0.3, 2};
    case 'SL2'
        block = 'Simple Gear';
        params = {'ratio', '2', 'rotation_direction', 'sdl.enum.shaftOutputDirection.same', ...
            'friction_model', [gl 'loadDependent'], 'T_noload', '0.1', 'T_nom', '3', 'efficiency_nom', '0.8', ...
            'w_thr', '0.1', 'mu_visc', '[0 0]'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.02, 0, 0, 1.5, 2.5; 'F', 'r', 0.1, 0.1, 0, 2, 1.7};
    case 'ST1'
        block = 'Simple Gear';
        params = [{'ratio', '2', 'rotation_direction', 'sdl.enum.shaftOutputDirection.opposite', ...
            'friction_model', [gl 'temperatureLoad'], 'temperature_TLU', tlu, 'load_TLU', '[0.5 2 5]', ...
            'efficiency_TLU2', matrix, 'w_thr', '0.1', 'mu_visc', '[0.01 0.02]', 'thermal_mass', '2'}, t0_part];
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.01, 0, 0, 4, 3; 'F', 'r', 0.05, 0.2, -1, 0.5, 2};
    case 'HL1'
        block = 'Harmonic Drive';
        params = {'n_ellipse', '100', 'n_circle', '102', 'friction_model', [gl 'loadDependent'], ...
            'T_noload', '0.002', 'T_nom', '5', 'efficiency_nom', '0.85', 'w_thr', '0.05', 'mu_visc', '[0.001 0.01]'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.0011, 0, 0, 0.2, 5; 'F', 'r', 0.5005, 2, -5, 0, 0};
    case 'HT1'
        block = 'Harmonic Drive';
        params = {'n_ellipse', '100', 'n_circle', '102', 'friction_model', [gl 'temperatureLoad'], ...
            'temperature_TLU', tlu, 'load_TLU', '[0.02 0.1 0.2]', 'efficiency_TLU2', matrix, 'w_thr', '0.05', ...
            'mu_visc', '[0.001 0.01]', 'thermal_mass', '1', 'T_init', '299'};
        left = {'B'}; right = {'F'};
        ext = {'B', 'r', 0.001, 0, 0, 0.3, 5; 'F', 'r', 0.5, 2, -5, 0, 0};
    case 'VE1'
        block = 'Simple Gear with Variable Efficiency';
        params = {'ratio', '2', 'rotation_direction', 'sdl.enum.shaftOutputDirection.opposite', ...
            'min_efficiency', '0.15', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]'};
        left = {'B'}; right = {'F'};
        signal = {0.6, 0.5, 2};
        ext = {'B', 'r', 0.01, 0, 0, 2, 3; 'F', 'r', 0.05, 0.2, -0.5, 0.3, 2};
    case 'VE2'
        block = 'Simple Gear with Variable Efficiency';
        params = [{'ratio', '3', 'rotation_direction', 'sdl.enum.shaftOutputDirection.same', ...
            'min_efficiency', '0.3', 'pwr_thr', '0.5', 'mu_visc', '[0.01 0.02]', ...
            'thermal_port', 'simscape.enum.thermaleffects.model', 'thermal_mass', '2'}, t0_part];
        left = {'B'}; right = {'F'};
        signal = {0.55, 0.35, 1.5};
        ext = {'B', 'r', 0.01, 0, 0, 3, 3; 'F', 'r', 0.05, 0.2, -0.5, 0.5, 2};
    otherwise
        error('unknown model %s', name);
end
add_block(['sdl_lib/Gears/' block], [model '/G'], params{:});
g = ports(model, 'G');
port = struct();
heat_port = [];
offset = 0;
if ~isempty(signal)
    % 효율 신호 E는 LConn(1)이다. 바깥 포트는 그 뒤에 온다.
    [signal_bias, signal_amp, signal_w] = signal{:};
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/Eff'], 'amplitude', num2str(signal_amp, 17), ...
        'bias', num2str(signal_bias, 17), 'frequency_SI', num2str(signal_w/(2*pi), 17), 'phase', '0');
    link(model, ports(model, 'Eff').RConn(1), g.LConn(1));
    offset = 1;
end
for k = 1:numel(left)
    port.(left{k}) = g.LConn(k + offset);
end
for k = 1:numel(right)
    port.(right{k}) = g.RConn(k);
end
if numel(g.LConn) > numel(left) + offset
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
