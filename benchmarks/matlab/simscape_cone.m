function model = simscape_cone(output_folder, build_name)
% 작업 034: Simscape Driveline Cone Clutch의 시험 모델 K1~K4를 풀어 CSV로 쓴다.
% 사용: simscape_cone()              -> benchmarks/data/simscape_cone_<이름>.csv
%       simscape_cone(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_cone([], 'K1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/034-cone-clutch/cone_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   K1 (6 s): 관성 0.3 (b, 10 rad/s), 관성 1 (f), Cone Clutch (PS, 기본값: 150/100 mm, 12 deg, mu_s 0.35, mu_k 0.3,
%      N_min 1 N), 감쇠 0.5와 비틀림 스프링 2 (f-기준), 토크 0.6 sin(2t) -> b, N = 17 - 17 cos(1.5 t) N.
%      mu_visc = 0.05로 둔다 (블록이 쓰지 않음을 결과로 확인한다. 기준해는 0).
%   K2 (5 s): 관성 0.2 (b), 관성 0.5 (f), Cone Clutch (PS, 200/120 mm, 20 deg, mu_s 0.4, mu_k 0.3, N_min 5 N, 처음 잠김),
%      비틀림 스프링 5 (f-기준), 토크 1 + 1.5 sin(pi t) -> b, N = 20 N.
%   K3 (8 s): K1의 회전 쪽, Cone Clutch (conserving, 기본 연결: 방향 +, 뒤 멈춤, 틈 3 mm, k 1e6, c 1e3, b_l 100),
%      질량 0.5 kg (S), 힘 5 + 30 sin(t) N -> S.
%   K4 (6 s): K2의 관성·스프링·토크, Cone Clutch (conserving, 방향 -, 뒤 멈춤 없음, 처음 위치 -3.02 mm, 처음 잠김,
%      기본 원뿔, mu_s 0.4, mu_k 0.3, N_min 2 N), 질량 0.5 kg (S), 힘 -14 - 16 cos(1.3 t) N -> S.
%   모든 관성과 질량은 처음 속도를 High로 준다.
%   출력: K1, K2 [w_b, w_f], K3, K4 [w_b, w_f, X] (운동 센서와 클러치 출력 X).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개.

model = '';
names = {'K1', 'K2', 'K3', 'K4'};
stop_s = struct('K1', 6, 'K2', 5, 'K3', 8, 'K4', 6);
headers = struct('K1', 't_s,w_b,w_f', 'K2', 't_s,w_b,w_f', 'K3', 't_s,w_b,w_f,x', 'K4', 't_s,w_b,w_f,x');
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
    file_id = fopen(fullfile(output_folder, ['simscape_cone_' name '.csv']), 'w');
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
function add_source(model, path, name, port, ref, signal)
add_block(path, [model '/' name]);
link(model, ports(model, signal).RConn(1), ports(model, name).RConn(1));
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(2), ref);
end

function add_sensor(model, path, name, port, ref, first_output)
add_block(path, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), first_output);
end

function model = build_case(name)
model = ['cone_' name];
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
torque_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
force_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source';
cone = 'sdl_lib/Clutches/Cone Clutch';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
if strcmp(name, 'K1') || strcmp(name, 'K3')
    add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.3', 'w_specify', 'on', 'w_priority', 'High', 'w', '10');
    add_block([R 'Inertia'], [model '/JF'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
else
    add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.2', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
    add_block([R 'Inertia'], [model '/JF'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
end
b = ports(model, 'JB').LConn(1);
f = ports(model, 'JF').LConn(1);
switch name
    case 'K1'
        add_block(cone, [model '/Clutch'], 'mu_visc', '0.05');
        add_sine(model, 'N', '17', '17', '1.5/(2*pi)', '-pi/2', 'N');
    case 'K2'
        add_block(cone, [model '/Clutch'], 'd_o', '200', 'd_i', '120', 'theta', '20', 'mu_static', '0.4', ...
            'mu_coulomb', '0.3', 'force_min', '5', 'initial_state_locked', 'sdl.enum.initial_lock.locked');
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/N'], 'constant', '20', 'constant_unit', 'N');
    case 'K3'
        add_block(cone, [model '/Clutch'], 'shift_linkage', 'sdl.enum.shift_linkage.conserving');
        add_sine(model, 'Fs', '30', '5', '1/(2*pi)', '0', 'N');
    case 'K4'
        add_block(cone, [model '/Clutch'], 'shift_linkage', 'sdl.enum.shift_linkage.conserving', ...
            'direction', 'sdl.enum.shift_linkage_direction.negative', 'back_stop', 'false', 'init_pos', '-3.02', ...
            'initial_state_locked', 'sdl.enum.initial_lock.locked', 'mu_static', '0.4', 'mu_coulomb', '0.3', 'force_min', '2');
        add_sine(model, 'Fs', '-16', '-14', '1.3/(2*pi)', 'pi/2', 'N');
end
clutch = ports(model, 'Clutch');
link(model, clutch.LConn(2), b);
if strcmp(name, 'K1') || strcmp(name, 'K2')
    link(model, ports(model, 'N').RConn(1), clutch.LConn(1));
    link(model, clutch.RConn(1), f);
else
    % conserving: 왼쪽 (S, B), 오른쪽 (X, F).
    link(model, clutch.RConn(2), f);
    add_block([T 'Mechanical Translational Reference'], [model '/RefT']);
    ref_t = ports(model, 'RefT').LConn(1);
    add_block([T 'Mass'], [model '/M'], 'mass', '0.5', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
    s = ports(model, 'M').LConn(1);
    link(model, clutch.LConn(1), s);
    add_source(model, force_source, 'SrcS', s, ref_t, 'Fs');
end
if strcmp(name, 'K1') || strcmp(name, 'K3')
    add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '0.5'}, f, ref);
    add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '2'}, f, ref);
    add_sine(model, 'tau', '0.6', '0', '2/(2*pi)', '0', 'N*m');
else
    add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '5'}, f, ref);
    add_sine(model, 'tau', '1.5', '1', '0.5', '0', 'N*m');
end
add_source(model, torque_source, 'Src', b, ref, 'tau');
add_sensor(model, rotational_sensor, 'SensB', b, ref, 1);
add_sensor(model, rotational_sensor, 'SensF', f, ref, 2);
if strcmp(name, 'K3') || strcmp(name, 'K4')
    add_output(model, clutch.RConn(1), 3);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
