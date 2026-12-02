function model = simscape_modal_dog_clutch(output_folder, build_name)
% 작업 040: Simscape Driveline Dog Clutch (Dynamic modal, conserving)의 시험 모델 MD1, MD2, MD3을 풀어 CSV로 쓴다.
% 사용: simscape_modal_dog_clutch()              -> benchmarks/data/simscape_modal_dog_clutch_<이름>.csv
%       simscape_modal_dog_clutch(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_modal_dog_clutch([], 'MD1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/040-dog-clutch-modal/dm_models.jl과 같은 블록, 같은 매개변수):
%   MD1 (4 s): 관성 H 0.05 (20 rad/s), 관성 R 0.1 (0), 감쇠 0.05 (H - 기준), 0.1 (R - 기준), 2 (H - R).
%       τ_H = 계단 0.5 s +2, 2.5 s −2. 링 질량 1 kg (처음 속도 0), F = 계단 0 s +40, 1.0 s −100, 2.0 s +120.
%   MD2 (2 s): direction negative, init_pos −13 mm. 관성 H 0.02 (5), 관성 R 0.04 (5), 감쇠 0.3 (R - 기준),
%       τ_H = 1.5 sin(3π t). 링 0.5 kg, F = −30 + 계단 0.5 s +45, 0.56 s −45, 1.0 s +90.
%   MD3 (1 s): back_stop false, engagement_block_stiffness 1e5, engagement_block_damping 50, init_pos 1 mm.
%       관성 H 0.01 (3), 관성 R 0.01 (0), 감쇠 0.05 (H - R), τ_H 0.04 N·m. 링 0.2 kg, F = 30 sin(4π t).
%   Dog Clutch 포트: LConn(1) = S, LConn(2) = H, RConn(1) = X, RConn(2) = R. 토크 센서는 관성 H와 클러치 H 사이.
%   출력: [ω_H, ω_R, T, X].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
names = {'MD1', 'MD2', 'MD3'};
stop_s = struct('MD1', 4, 'MD2', 2, 'MD3', 1);
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    name = names{k};
    model = build_case(name);
    t_end = stop_s.(name);
    set_param(model, 'StopTime', num2str(t_end), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %g, 101)', t_end));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_modal_dog_clutch_' name '.csv']), 'w');
    fprintf(file_id, 't_s,w_h,w_r,torque,x\n');
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_two_port(model, path, name, parameters, r_port, c_port)
add_block(path, [model '/' name], parameters{:});
link(model, ports(model, name).LConn(1), r_port);
link(model, ports(model, name).RConn(1), c_port);
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end

% 사인 신호 bias + amplitude sin(2 pi f t + phase)를 만든다. unit은 물리 단위다.
function add_sine(model, name, amplitude, bias, frequency_hz, phase, unit)
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/' name], 'amplitude', amplitude, ...
    'amplitude_unit', unit, 'bias', bias, 'bias_unit', unit, 'frequency_SI', frequency_hz, 'phase', phase);
end

function add_constant(model, name, value, unit)
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/' name], 'constant', value, 'constant_unit', unit);
end

% 계단의 합 신호: items = [시각, 변화량; ...]. Simulink 계단을 더해 Simulink-PS 변환기 (도함수 0, 단위 unit)로 넣는다.
% 블록 이름 앞에 prefix를 붙인다 (한 모델에 둘 이상).
function signal = add_step_sum(model, items, unit, prefix)
count = size(items, 1);
add_block('simulink/Math Operations/Add', [model '/' prefix 'Sum'], 'Inputs', repmat('+', 1, count));
for m = 1:count
    add_block('simulink/Sources/Step', [model '/' prefix 'St' num2str(m)], 'Time', num2str(items(m, 1), 17), ...
        'Before', '0', 'After', num2str(items(m, 2), 17));
    add_line(model, [prefix 'St' num2str(m) '/1'], [prefix 'Sum/' num2str(m)]);
end
add_block('nesl_utility/Simulink-PS Converter', [model '/' prefix 'SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', unit);
add_line(model, [prefix 'Sum/1'], [prefix 'SPS/1']);
signal = ports(model, [prefix 'SPS']).RConn(1);
end

% PS 신호 둘의 합 (PS Add).
function signal = add_ps_sum(model, name, a, b)
add_block('fl_lib/Physical Signals/Functions/PS Add', [model '/' name]);
link(model, a, ports(model, name).LConn(1));
link(model, b, ports(model, name).LConn(2));
signal = ports(model, name).RConn(1);
end

function add_sensor(model, path, name, port, ref, first_output)
add_block(path, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), first_output);
end

function model = build_case(name)
model = ['modal_dog_clutch_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
R = 'fl_lib/Mechanical/Rotational Elements/';
T = 'fl_lib/Mechanical/Translational Elements/';
S = 'fl_lib/Mechanical/Mechanical Sensors/';
rotational_sensor = sprintf('%sIdeal Rotational\nMotion Sensor', S);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
add_block([T 'Mechanical Translational Reference'], [model '/TRef']);
tref = ports(model, 'TRef').LConn(1);
base = {'model', 'sdl.enum.dog_clutch_model.dynamicmodal', 'shift_linkage', 'sdl.enum.shift_linkage.conserving'};
switch name
    case 'MD1'
        jh = {'0.05', '20'}; jr = {'0.1', '0'}; ring_mass = '1';
        params = base;
    case 'MD2'
        jh = {'0.02', '5'}; jr = {'0.04', '5'}; ring_mass = '0.5';
        params = [base, {'direction', 'sdl.enum.shift_linkage_direction.negative', 'init_pos', '-13', 'init_pos_unit', 'mm'}];
    case 'MD3'
        jh = {'0.01', '3'}; jr = {'0.01', '0'}; ring_mass = '0.2';
        params = [base, {'back_stop', 'false', 'engagement_block_stiffness', '1e5', 'engagement_block_damping', '50', ...
            'init_pos', '1', 'init_pos_unit', 'mm'}];
end
add_block([R 'Inertia'], [model '/JH'], 'inertia', jh{1}, 'w_specify', 'on', 'w_priority', 'High', 'w', jh{2});
add_block([R 'Inertia'], [model '/JR'], 'inertia', jr{1}, 'w_specify', 'on', 'w_priority', 'High', 'w', jr{2});
h = ports(model, 'JH').LConn(1);
r = ports(model, 'JR').LConn(1);
add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
link(model, h, ports(model, 'TS').LConn(1));
link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
link(model, ports(model, 'D').RConn(2), r);
switch name
    case 'MD1'
        add_two_port(model, [R 'Rotational Damper'], 'dH', {'D', '0.05'}, h, ref);
        add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.1'}, r, ref);
        add_two_port(model, [R 'Rotational Damper'], 'dC', {'D', '2'}, h, r);
        torque = add_step_sum(model, [0.5 2; 2.5 -2], 'N*m', 'tau');
        force = add_step_sum(model, [0 40; 1.0 -100; 2.0 120], 'N', 'f');
    case 'MD2'
        add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.3'}, r, ref);
        add_sine(model, 'tH', '1.5', '0', '1.5', '0', 'N*m');
        torque = ports(model, 'tH').RConn(1);
        steps = add_step_sum(model, [0.5 45; 0.56 -45; 1.0 90], 'N', 'f');
        add_constant(model, 'Fbase', '-30', 'N');
        force = add_ps_sum(model, 'Fsum', ports(model, 'Fbase').RConn(1), steps);
    case 'MD3'
        add_two_port(model, [R 'Rotational Damper'], 'dC', {'D', '0.05'}, h, r);
        add_constant(model, 'tH', '0.04', 'N*m');
        torque = ports(model, 'tH').RConn(1);
        add_sine(model, 'F', '30', '0', '2', '0', 'N');
        force = ports(model, 'F').RConn(1);
end
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/srcH']);
link(model, torque, ports(model, 'srcH').RConn(1));
link(model, ports(model, 'srcH').LConn(1), h);
link(model, ports(model, 'srcH').RConn(2), ref);
s = ports(model, 'D').LConn(1);
add_block([T 'Mass'], [model '/M'], 'mass', ring_mass, 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
link(model, ports(model, 'M').LConn(1), s);
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
link(model, force, ports(model, 'FS').RConn(1));
link(model, ports(model, 'FS').LConn(1), s);
link(model, ports(model, 'FS').RConn(2), tref);
add_sensor(model, rotational_sensor, 'SensH', h, ref, 1);
add_sensor(model, rotational_sensor, 'SensR', r, ref, 2);
add_output(model, ports(model, 'TS').RConn(2), 3);
add_output(model, ports(model, 'D').RConn(1), 4);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
