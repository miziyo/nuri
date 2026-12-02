function model = simscape_disc_brake(output_folder, build_name)
% 작업 036: Simscape Driveline Disc Brake의 시험 모델 R1, R2를 풀어 CSV로 쓴다.
% 사용: simscape_disc_brake()              -> benchmarks/data/simscape_disc_brake_<이름>.csv
%       simscape_disc_brake(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_disc_brake([], 'R1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/036-disc-brake/disc_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   R1 (6 s): 관성 0.2 kg m^2 (a, 처음 8 rad/s), 토크 1 + 0.8 sin(2t) N m -> a, Disc Brake (기본값: 평균 반지름
%      150 mm, 실린더 지름 10 mm, 패드 2, mu_s 0.9, mu_k 0.7, breakaway 0.1 rad/s, 점성 0), P = 2e5 + 4e5 sin(1.2 t) Pa.
%   R2 (6 s): 관성 0.5 (a, 6 rad/s), 관성 0.3 (b, 6 rad/s), 비틀림 스프링 3 N m/rad (a-b), Disc Brake (b; 120 mm,
%      15 mm, 패드 4, mu_s 0.5, mu_k 0.4, breakaway 0.25 rad/s, 점성 0.3 N m s/rad), 토크 0.5 sin(3t) -> a,
%      P = 0.5e5 + 2e5 sin(0.8 t) Pa (0을 지난다).
%   모든 관성은 처음 속도를 High로 준다. Disc Brake 포트: LConn(1) = P, LConn(2) = S.
%   출력: R1 [w, angle], R2 [w_a, w_b] (운동 센서).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개.

model = '';
names = {'R1', 'R2'};
stop_s = struct('R1', 6, 'R2', 6);
headers = struct('R1', 't_s,w,angle', 'R2', 't_s,w_a,w_b');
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
    file_id = fopen(fullfile(output_folder, ['simscape_disc_brake_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', headers.(name));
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

% 원천 블록의 R을 port에, C를 기준에 이어 port 쪽에 양의 토크 (힘)를 준다 (031과 같은 연결).
function add_source(model, path, port, ref, signal)
add_block(path, [model '/Src']);
link(model, ports(model, signal).RConn(1), ports(model, 'Src').RConn(1));
link(model, ports(model, 'Src').LConn(1), port);
link(model, ports(model, 'Src').RConn(2), ref);
end

function add_sensor(model, path, name, port, ref, first_output)
add_block(path, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), first_output);
end

function model = build_case(name)
model = ['disc_brake_' name];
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
torque_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
brake = 'sdl_lib/Brakes & Detents/Rotational/Disc Brake';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'R1'
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.2', 'w_specify', 'on', 'w_priority', 'High', 'w', '8');
        a = ports(model, 'J').LConn(1);
        add_block(brake, [model '/Brake']);
        add_sine(model, 'P', '4e5', '2e5', '1.2/(2*pi)', '0', 'Pa');
        link(model, ports(model, 'P').RConn(1), ports(model, 'Brake').LConn(1));
        link(model, ports(model, 'Brake').LConn(2), a);
        add_sine(model, 'tau', '0.8', '1', '2/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_block(rotational_sensor, [model '/Sens']);
        link(model, ports(model, 'Sens').LConn(1), a);
        link(model, ports(model, 'Sens').RConn(1), ref);
        add_output(model, ports(model, 'Sens').RConn(2), 1);
        add_output(model, ports(model, 'Sens').RConn(3), 2);
    case 'R2'
        add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '6');
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.3', 'w_specify', 'on', 'w_priority', 'High', 'w', '6');
        a = ports(model, 'JA').LConn(1);
        b = ports(model, 'JB').LConn(1);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '3'}, a, b);
        add_block(brake, [model '/Brake'], 'r_mean', '120', 'bore', '15', 'n_pads', '4', 'mu_static', '0.5', ...
            'mu_coulomb', '0.4', 'brkwy_vel', '0.25', 'visc_coef', '0.3');
        add_sine(model, 'P', '2e5', '0.5e5', '0.8/(2*pi)', '0', 'Pa');
        link(model, ports(model, 'P').RConn(1), ports(model, 'Brake').LConn(1));
        link(model, ports(model, 'Brake').LConn(2), b);
        add_sine(model, 'tau', '0.5', '0', '3/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensA', a, ref, 1);
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 2);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
