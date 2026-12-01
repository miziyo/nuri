function model = simscape_brake(output_folder, build_name)
% 작업 033: Simscape Driveline Band Brake, Double-Shoe Brake, Disc Friction Clutch의 시험 모델 D1~D4를 풀어 CSV로 쓴다.
% 사용: simscape_brake()              -> benchmarks/data/simscape_brake_<이름>.csv
%       simscape_brake(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_brake([], 'D1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/033-brakes/brake_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   D1 (6 s): 관성 0.2 kg m^2 (a, 처음 8 rad/s), 토크 1 + 0.8 sin(2t) N m -> a, Band Brake (기본값: 드럼 반지름
%      150 mm, 감은 각 270 deg, mu 0.3, 점성 0.01, w_thr 0.01 rad/s), F = 3 + 4 sin(1.2 t) N (0을 지난다).
%   D2 (6 s): 관성 0.5 (a, 6 rad/s), 관성 0.3 (b, 6 rad/s), 비틀림 스프링 3 N m/rad (a-b), Double-Shoe Brake (b, 기본값),
%      토크 0.5 sin(3t) -> a, F = 20 + 15 sin(0.8 t) N.
%   D3 (6 s): 관성 0.3 (b, 10 rad/s), 관성 1 (f), Disc Friction Clutch (b-f, 기본값: 반지름 130 mm, 면 4,
%      피스톤 0.001 m^2, 감소 1, 문턱 100 Pa, mu_s 0.35, mu_k 0.3), 감쇠 0.5와 비틀림 스프링 2 (f-기준), 토크 0.6 sin(2t) -> b,
%      P = 10000 - 10000 cos(1.5 t) Pa.
%   D4 (5 s): 관성 0.2 (b), 관성 0.5 (f), Disc Friction Clutch (고리 지름 150/100 mm, 면 2, 피스톤 0.002 m^2,
%      감소 0.9, mu_s 0.4, mu_k 0.3, 점성 0.01), 비틀림 스프링 5 (f-기준), 토크 1 + 1.5 sin(pi t) -> b, P = 25000 Pa.
%   모든 관성은 처음 속도를 High로 준다.
%   출력: D1 [w, angle], D2 [w_a, w_b], D3 [w_b, w_f], D4 [w_b, w_f] (운동 센서).
%   D3의 스프링이 없으면 Simscape가 첫 잠김 (1.9708 s)에서 "일관된 초기 조건을 찾지 못함"으로 멈춘다 (문제 기록 033).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개.

model = '';
names = {'D1', 'D2', 'D3', 'D4'};
stop_s = struct('D1', 6, 'D2', 6, 'D3', 6, 'D4', 5);
headers = struct('D1', 't_s,w,angle', 'D2', 't_s,w_a,w_b', 'D3', 't_s,w_b,w_f', 'D4', 't_s,w_b,w_f');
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
    file_id = fopen(fullfile(output_folder, ['simscape_brake_' name '.csv']), 'w');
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
model = ['brake_' name];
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
disc = 'sdl_lib/Clutches/Disc Friction Clutch';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'D1'
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.2', 'w_specify', 'on', 'w_priority', 'High', 'w', '8');
        a = ports(model, 'J').LConn(1);
        add_block('sdl_lib/Brakes & Detents/Rotational/Band Brake', [model '/Brake']);
        add_sine(model, 'F', '4', '3', '1.2/(2*pi)', '0', 'N');
        link(model, ports(model, 'F').RConn(1), ports(model, 'Brake').LConn(1));
        link(model, ports(model, 'Brake').LConn(2), a);
        add_sine(model, 'tau', '0.8', '1', '2/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_block(rotational_sensor, [model '/Sens']);
        link(model, ports(model, 'Sens').LConn(1), a);
        link(model, ports(model, 'Sens').RConn(1), ref);
        add_output(model, ports(model, 'Sens').RConn(2), 1);
        add_output(model, ports(model, 'Sens').RConn(3), 2);
    case 'D2'
        add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '6');
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.3', 'w_specify', 'on', 'w_priority', 'High', 'w', '6');
        a = ports(model, 'JA').LConn(1);
        b = ports(model, 'JB').LConn(1);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '3'}, a, b);
        add_block('sdl_lib/Brakes & Detents/Rotational/Double-Shoe Brake', [model '/Brake']);
        add_sine(model, 'F', '15', '20', '0.8/(2*pi)', '0', 'N');
        link(model, ports(model, 'F').RConn(1), ports(model, 'Brake').LConn(1));
        link(model, ports(model, 'Brake').LConn(2), b);
        add_sine(model, 'tau', '0.5', '0', '3/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensA', a, ref, 1);
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 2);
    case 'D3'
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.3', 'w_specify', 'on', 'w_priority', 'High', 'w', '10');
        add_block([R 'Inertia'], [model '/JF'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        b = ports(model, 'JB').LConn(1);
        f = ports(model, 'JF').LConn(1);
        add_block(disc, [model '/Clutch']);
        add_sine(model, 'P', '10000', '10000', '1.5/(2*pi)', '-pi/2', 'Pa');
        link(model, ports(model, 'P').RConn(1), ports(model, 'Clutch').LConn(1));
        link(model, ports(model, 'Clutch').LConn(2), b);
        link(model, ports(model, 'Clutch').RConn(1), f);
        add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '0.5'}, f, ref);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '2'}, f, ref);
        add_sine(model, 'tau', '0.6', '0', '2/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, b, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 1);
        add_sensor(model, rotational_sensor, 'SensF', f, ref, 2);
    case 'D4'
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.2', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        add_block([R 'Inertia'], [model '/JF'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        b = ports(model, 'JB').LConn(1);
        f = ports(model, 'JF').LConn(1);
        add_block(disc, [model '/Clutch'], 'geometry_model', 'sdl.enum.friction_geometry.annular', 'nS', '2', ...
            'piston_area', '0.002', 'd_f', '0.9', 'mu_static', '0.4', 'mu_coulomb', '0.3', 'mu_visc', '0.01');
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/P'], 'constant', '25000', 'constant_unit', 'Pa');
        link(model, ports(model, 'P').RConn(1), ports(model, 'Clutch').LConn(1));
        link(model, ports(model, 'Clutch').LConn(2), b);
        link(model, ports(model, 'Clutch').RConn(1), f);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '5'}, f, ref);
        add_sine(model, 'tau', '1.5', '1', '0.5', '0', 'N*m');
        add_source(model, torque_source, b, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 1);
        add_sensor(model, rotational_sensor, 'SensF', f, ref, 2);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
