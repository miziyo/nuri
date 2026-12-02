function model = simscape_backlash_dog_clutch(output_folder, build_name)
% 작업 039: Simscape Driveline Dog Clutch (Dynamic with backlash)의 시험 모델 BK1, BK2, BK3을 풀어 CSV로 쓴다.
% 사용: simscape_backlash_dog_clutch()              -> benchmarks/data/simscape_backlash_dog_clutch_<이름>.csv
%       simscape_backlash_dog_clutch(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_backlash_dog_clutch([], 'BK1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/039-dog-clutch-models/bl_models.jl과 같은 블록, 같은 매개변수):
%   BK1 (3 s, PS): 관성 H 0.02 (10 rad/s), 토크 1 (H), 관성 R 0.05 (0), 감쇠 0.2 (R - 기준).
%       클러치 stiffness 200, damping 0.5. z = 램프 넷의 합 (0.02 m/s, 0.6 s부터 0, 2.0 s부터 −0.02 m/s, 2.6 s부터 0).
%   BK2 (4 s, conserving): 관성 H 0.05 (20 rad/s), 토크 2 (H), 감쇠 0.05 (H - 기준), 관성 R 0.1 (0), 감쇠 0.1 (R - 기준),
%       감쇠 0.2 (H - R). 클러치 stiffness 100, damping 1, engagement_velocity 6.5 rad/s. 링 질량 1 kg,
%       힘 원천 F = 계단의 합 (0.1 s에 30 N, 3.0 s에 −60 N).
%   BK3 (1 s, conserving): 관성 H 0.01 (0), 토크 80 sin(4π t) (H), 관성 R 0.02 (0), 감쇠 0.5 (R - 기준).
%       클러치 stiffness 100, damping 1, direction negative, init_pos −8 mm, fric_coeff 0.01, radius 100 mm. 링 질량 2 kg, F = −20 N.
%   Dog Clutch 포트: LConn(1) = S, LConn(2) = H, RConn(1) = X, RConn(2) = R. 토크 센서는 관성 H와 클러치 H 사이에 있다.
%   그 밖은 기본값 (backlash 10°, 이빨 6, gap 3 mm, tooth height 10 mm, overlap 3 mm, transl_stiffness 1e6, transl_damping 1e3,
%   visc_fric_transl 100, back_stop 켬).
%   출력: [ω_H, ω_R, T, X] (운동 센서 H, R, 토크 센서, X).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개.

model = '';
names = {'BK1', 'BK2', 'BK3'};
stop_s = struct('BK1', 3, 'BK2', 4, 'BK3', 1);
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
    file_id = fopen(fullfile(output_folder, ['simscape_backlash_dog_clutch_' name '.csv']), 'w');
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

% 원천 블록의 R을 port에, C를 기준에 이어 port 쪽에 양의 토크를 준다.
function add_torque(model, name, port, ref, signal)
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/' name]);
link(model, ports(model, signal).RConn(1), ports(model, name).RConn(1));
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(2), ref);
end

function add_constant(model, name, value, unit)
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/' name], 'constant', value, 'constant_unit', unit);
end

% 계단 또는 램프의 합 신호: kind = 'Step' 또는 'Ramp', items = [시각, 값; ...] (계단은 변화량, 램프는 기울기).
% Simulink 블록을 더해 Simulink-PS 변환기 (도함수 0, 단위 unit)로 넣는다.
function signal = add_sum_signal(model, kind, items, unit)
count = size(items, 1);
add_block('simulink/Math Operations/Add', [model '/Sum'], 'Inputs', repmat('+', 1, count));
for m = 1:count
    block = [model '/St' num2str(m)];
    if strcmp(kind, 'Step')
        add_block('simulink/Sources/Step', block, 'Time', num2str(items(m, 1), 17), ...
            'Before', '0', 'After', num2str(items(m, 2), 17));
    else
        add_block('simulink/Sources/Ramp', block, 'start', num2str(items(m, 1), 17), ...
            'slope', num2str(items(m, 2), 17), 'InitialOutput', '0');
    end
    add_line(model, ['St' num2str(m) '/1'], ['Sum/' num2str(m)]);
end
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', unit);
add_line(model, 'Sum/1', 'SPS/1');
signal = ports(model, 'SPS').RConn(1);
end

function add_sensor(model, path, name, port, ref, first_output)
add_block(path, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), first_output);
end

function model = build_case(name)
model = ['backlash_dog_clutch_' name];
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
base = {'model', 'sdl.enum.dog_clutch_model.backlash', 'clutch_stiffness', '100', 'clutch_damping', '1'};
switch name
    case 'BK1'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.02', 'w_specify', 'on', 'w_priority', 'High', 'w', '10');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        params = {'model', 'sdl.enum.dog_clutch_model.backlash', 'clutch_stiffness', '200', 'clutch_damping', '0.5'};
    case 'BK2'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.05', 'w_specify', 'on', 'w_priority', 'High', 'w', '20');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        params = [base, {'shift_linkage', 'sdl.enum.shift_linkage.conserving', 'engagement_velocity', '6.5', ...
            'engagement_velocity_unit', 'rad/s'}];
    case 'BK3'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.02', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        params = [base, {'shift_linkage', 'sdl.enum.shift_linkage.conserving', 'direction', ...
            'sdl.enum.shift_linkage_direction.negative', 'init_pos', '-8', 'init_pos_unit', 'mm', ...
            'fric_coeff', '0.01', 'radius', '100', 'radius_unit', 'mm'}];
end
h = ports(model, 'JH').LConn(1);
r = ports(model, 'JR').LConn(1);
add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], params{:});
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/TS']);
link(model, h, ports(model, 'TS').LConn(1));
link(model, ports(model, 'TS').RConn(1), ports(model, 'D').LConn(2));
link(model, ports(model, 'D').RConn(2), r);
switch name
    case 'BK1'
        add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.2'}, r, ref);
        add_constant(model, 'tH', '1', 'N*m');
        add_torque(model, 'srcH', h, ref, 'tH');
        z = add_sum_signal(model, 'Ramp', [0 0.02; 0.6 -0.02; 2.0 -0.02; 2.6 0.02], 'm');
        link(model, z, ports(model, 'D').LConn(1));
    otherwise
        if strcmp(name, 'BK2')
            add_two_port(model, [R 'Rotational Damper'], 'dH', {'D', '0.05'}, h, ref);
            add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.1'}, r, ref);
            add_two_port(model, [R 'Rotational Damper'], 'dC', {'D', '0.2'}, h, r);
            add_constant(model, 'tH', '2', 'N*m');
            force = add_sum_signal(model, 'Step', [0.1 30; 3.0 -60], 'N');
            ring_mass = '1';
        else
            add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.5'}, r, ref);
            add_sine(model, 'tH', '80', '0', '2', '0', 'N*m');
            add_constant(model, 'F', '-20', 'N');
            force = ports(model, 'F').RConn(1);
            ring_mass = '2';
        end
        add_torque(model, 'srcH', h, ref, 'tH');
        add_block([T 'Mechanical Translational Reference'], [model '/TRef']);
        tref = ports(model, 'TRef').LConn(1);
        s = ports(model, 'D').LConn(1);
        add_block([T 'Mass'], [model '/M'], 'mass', ring_mass);
        link(model, ports(model, 'M').LConn(1), s);
        add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
        link(model, force, ports(model, 'FS').RConn(1));
        link(model, ports(model, 'FS').LConn(1), s);
        link(model, ports(model, 'FS').RConn(2), tref);
end
add_sensor(model, rotational_sensor, 'SensH', h, ref, 1);
add_sensor(model, rotational_sensor, 'SensR', r, ref, 2);
add_output(model, ports(model, 'TS').RConn(2), 3);
add_output(model, ports(model, 'D').RConn(1), 4);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
