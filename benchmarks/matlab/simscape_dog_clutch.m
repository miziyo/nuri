function model = simscape_dog_clutch(output_folder, build_name)
% 작업 038: Simscape Driveline Dog Clutch (Two-mode)의 시험 모델 G1, G2, G3을 풀어 CSV로 쓴다.
% 사용: simscape_dog_clutch()              -> benchmarks/data/simscape_dog_clutch_<이름>.csv
%       simscape_dog_clutch(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_dog_clutch([], 'G1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/038-dog-clutch/dog_models.jl의 build_model과 같은 블록, 같은 매개변수):
%   G1 (5 s, 논리): 관성 H 0.5 (5 rad/s), 토크 1 (H), 감쇠 0.2 (H - 기준), 관성 R 1 (0), 토크 4 (R), 감쇠 0.1 (R - 기준).
%      S = 계단의 합: 0.52 s에 1, 3.03 s에 0, 3.12 s에 1.
%   G2 (6 s, 논리): 관성 H 1 (0.3 rad/s), 토크 0.5 sin 3t (H), 관성 R 2 (0),
%      Simple Gear 비 3 (B = 클러치 R, F = 관성 R, 반대 방향), 비틀림 스프링 4 (관성 R - 기준). S: 0.21 s에 1, 2.53 s에 0, 3.47 s에 1.
%   G3 (6 s, PS): 관성 H 0.4 (3 rad/s), 토크 0.6 sin 2t (H), 관성 R 0.6 (3.8 rad/s), 감쇠 0.05, 스프링 0.5 (R - 기준),
%      z = 0.008 + 0.007 sin 1.5t [m] (Abstract shift linkage control = Physical signal).
%   Dog Clutch 포트: LConn(1) = S, LConn(2) = H, RConn(1) = X, RConn(2) = R. 기본값 (w_threshold 5 rpm, gap 3 mm,
%   tooth height 10 mm, engagement overlap 3 mm).
%   출력: [ω_H, ω_R, X] (운동 센서 H, R과 X).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개 (계단 시각과 겹치지 않음).

model = '';
names = {'G1', 'G2', 'G3'};
stop_s = struct('G1', 5, 'G2', 6, 'G3', 6);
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
    file_id = fopen(fullfile(output_folder, ['simscape_dog_clutch_' name '.csv']), 'w');
    fprintf(file_id, 't_s,w_h,w_r,x\n');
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

% 계단의 합 S (논리 신호): steps = [시각, 변화; ...]. Simulink 계단을 더해 Simulink-PS 변환기 (도함수 0)로 넣는다.
function signal = add_steps(model, steps)
count = size(steps, 1);
add_block('simulink/Math Operations/Add', [model '/Sum'], 'Inputs', repmat('+', 1, count));
for m = 1:count
    add_block('simulink/Sources/Step', [model '/St' num2str(m)], 'Time', num2str(steps(m, 1), 17), ...
        'Before', '0', 'After', num2str(steps(m, 2), 17));
    add_line(model, ['St' num2str(m) '/1'], ['Sum/' num2str(m)]);
end
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero');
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
model = ['dog_clutch_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
R = 'fl_lib/Mechanical/Rotational Elements/';
S = 'fl_lib/Mechanical/Mechanical Sensors/';
rotational_sensor = sprintf('%sIdeal Rotational\nMotion Sensor', S);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'G1'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '5');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        h = ports(model, 'JH').LConn(1);
        r = ports(model, 'JR').LConn(1);
        add_block('sdl_lib/Clutches/Dog Clutch', [model '/D']);
        link(model, ports(model, 'D').LConn(2), h);
        link(model, ports(model, 'D').RConn(2), r);
        add_two_port(model, [R 'Rotational Damper'], 'dH', {'D', '0.2'}, h, ref);
        add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.1'}, r, ref);
        add_constant(model, 'tH', '1', 'N*m');
        add_torque(model, 'srcH', h, ref, 'tH');
        add_constant(model, 'tR', '4', 'N*m');
        add_torque(model, 'srcR', r, ref, 'tR');
        signal = add_steps(model, [0.52 1; 3.03 -1; 3.12 1]);
        sensor_r = r;
    case 'G2'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0.3');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '2', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        h = ports(model, 'JH').LConn(1);
        j = ports(model, 'JR').LConn(1);
        add_block('sdl_lib/Clutches/Dog Clutch', [model '/D']);
        add_block('sdl_lib/Gears/Simple Gear', [model '/G'], 'ratio', '3');
        link(model, ports(model, 'D').LConn(2), h);
        link(model, ports(model, 'D').RConn(2), ports(model, 'G').LConn(1));
        link(model, ports(model, 'G').RConn(1), j);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '4'}, j, ref);
        add_sine(model, 'tH', '0.5', '0', '3/(2*pi)', '0', 'N*m');
        add_torque(model, 'srcH', h, ref, 'tH');
        signal = add_steps(model, [0.21 1; 2.53 -1; 3.47 1]);
        sensor_r = j;
    case 'G3'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.4', 'w_specify', 'on', 'w_priority', 'High', 'w', '3');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '0.6', 'w_specify', 'on', 'w_priority', 'High', 'w', '3.8');
        h = ports(model, 'JH').LConn(1);
        r = ports(model, 'JR').LConn(1);
        add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], 'shift_linkage_twomode', 'sdl.enum.shift_linkage_twomode.PS');
        link(model, ports(model, 'D').LConn(2), h);
        link(model, ports(model, 'D').RConn(2), r);
        add_two_port(model, [R 'Rotational Damper'], 'dR', {'D', '0.05'}, r, ref);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '0.5'}, r, ref);
        add_sine(model, 'tH', '0.6', '0', '2/(2*pi)', '0', 'N*m');
        add_torque(model, 'srcH', h, ref, 'tH');
        add_sine(model, 'Z', '0.007', '0.008', '1.5/(2*pi)', '0', 'm');
        signal = ports(model, 'Z').RConn(1);
        sensor_r = r;
end
link(model, signal, ports(model, 'D').LConn(1));
add_sensor(model, rotational_sensor, 'SensH', h, ref, 1);
add_sensor(model, rotational_sensor, 'SensR', sensor_r, ref, 2);
add_output(model, ports(model, 'D').RConn(1), 3);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
