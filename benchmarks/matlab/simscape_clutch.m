function model = simscape_clutch(output_folder, build_name)
% 작업 032: Simscape Driveline 클러치·마찰 블록의 시험 모델 C1~C5를 풀어 CSV로 쓴다.
% 사용: simscape_clutch()              -> benchmarks/data/simscape_clutch_<이름>.csv
%       simscape_clutch(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_clutch([], 'C1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/032-clutch/models.jl의 build와 같은 블록, 같은 매개변수):
%   C1 (8 s): 관성 0.5 kg m^2 (B), 토크 0.5 + 2.5 sin(pi t) N m -> B, Logic-Controlled Clutch (즉시, E = 1,
%      운동 마찰 1 N m, 정지 마찰 1.5 N m), 관성 1 (F), 비틀림 스프링 4 N m/rad와 감쇠 1 N m s/rad (F-기준).
%   C2 (5 s): 관성 0.3 (B, 처음 10 rad/s), 토크 0.5 sin(3t) -> B, Logic-Controlled Clutch (시간 상수 0.1 s,
%      운동 2, 정지 3), E = 계단 0 -> 1 (t = 0.5)와 1 -> 0 (t = 3), 관성 1 (F) + 감쇠 0.4 (F-기준).
%   C3 (4 s): 관성 0.2 (H), 토크 0.5 + 1.5 sin(2 pi t) -> H, Unidirectional Clutch (positive, H-R),
%      관성 1 (R) + 감쇠 0.5 (R-기준).
%   C4 (8 s): Nuri 모델은 질량 1 kg (a) + 직선 스프링 20 N/m (a-기준), Loaded-Contact Translational Friction
%      (B = a, F = b, mu_s 0.3, mu_k 0.2, 문턱 1 N, 점성 0.1 N/(m/s)), N = 10 + 5 sin(3t) N, 질량 2 kg (b),
%      힘 6 sin(1.5 t) N -> b다. Simscape는 같은 미분식의 회전 쌍둥이로 푼다: 관성 1 (a) + 비틀림 스프링 20,
%      Loaded-Contact Rotational Friction (반지름 1 m, 같은 mu, 문턱, 점성 0.1), 관성 2 (b), 토크 6 sin(1.5 t).
%      R2026a의 Loaded-Contact Translational Friction은 첫 모드 전환 (t = 0.7402)에서 "일관된 초기 조건을 찾지
%      못함 (특이 행렬)"으로 멈춘다 (점성 0, 문턱 0, 처음 미끄럼, 한 질량 모델, ode23t도 같다: 문제 기록 032).
%      그 모델은 simscape_clutch([], 'C4T')로 만들어 재현할 수 있다.
%   C5 (8 s): 관성 0.5 (a, 처음 3 rad/s), 토크 1.2 sin(2t) -> a, Loaded-Contact Rotational Friction (B = a,
%      F = c, 고리 지름 0.15/0.1 m, mu_s 0.35, mu_k 0.3, 문턱 1 N), N = 50 - 50 cos(pi t/2) N, 브레이크 몸체
%      관성 1 (c) + 비틀림 스프링 10과 감쇠 0.5 (c-기준). 브레이크를 기준에 직접 이으면 잠기는 순간
%      (t = 2.216) "일관된 초기 조건을 찾지 못함"으로 멈춘다 (문제 기록 032).
%   모든 관성과 질량은 처음 속도를 High로 준다 (029 1.2, 031 1.3: 초기화가 값을 옮기지 않게).
%   출력: C1, C2 [w_B, w_F], C3 [w_H, w_R], C4 [v_a, v_b], C5 [w_a, w_c] (운동 센서).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto (끝 시각 / 50). 기록 시각 101개.

model = '';
names = {'C1', 'C2', 'C3', 'C4', 'C5'};
stop_s = struct('C1', 8, 'C2', 5, 'C3', 4, 'C4', 8, 'C5', 8);
headers = struct('C1', 't_s,w_b,w_f', 'C2', 't_s,w_b,w_f', 'C3', 't_s,w_h,w_r', 'C4', 't_s,v_a,v_b', 'C5', 't_s,w_a,w_c');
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
    file_id = fopen(fullfile(output_folder, ['simscape_clutch_' name '.csv']), 'w');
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
model = ['clutch_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
T = 'fl_lib/Mechanical/Translational Elements/';
R = 'fl_lib/Mechanical/Rotational Elements/';
S = 'fl_lib/Mechanical/Mechanical Sensors/';
rotational_sensor = sprintf('%sIdeal Rotational\nMotion Sensor', S);
translational_sensor = sprintf('%sIdeal Translational\nMotion Sensor', S);
torque_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
if strcmp(name, 'C4T')
    add_block([T 'Mechanical Translational Reference'], [model '/Ref']);
else
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
end
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'C1'
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        add_block([R 'Inertia'], [model '/JF'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        b = ports(model, 'JB').LConn(1);
        f = ports(model, 'JF').LConn(1);
        add_block(sprintf('sdl_lib/Clutches/Logic-Controlled\nClutch'), [model '/Clutch'], 't_friction', '1', ...
            't_locked', '1.5');
        add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/E'], 'constant', '1');
        link(model, ports(model, 'E').RConn(1), ports(model, 'Clutch').LConn(1));
        link(model, ports(model, 'Clutch').LConn(2), b);
        link(model, ports(model, 'Clutch').RConn(1), f);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '4'}, f, ref);
        add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '1'}, f, ref);
        add_sine(model, 'tau', '2.5', '0.5', '0.5', '0', 'N*m');
        add_source(model, torque_source, b, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 1);
        add_sensor(model, rotational_sensor, 'SensF', f, ref, 2);
    case 'C2'
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.3', 'w_specify', 'on', 'w_priority', 'High', 'w', '10');
        add_block([R 'Inertia'], [model '/JF'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        b = ports(model, 'JB').LConn(1);
        f = ports(model, 'JF').LConn(1);
        add_block(sprintf('sdl_lib/Clutches/Logic-Controlled\nClutch'), [model '/Clutch'], 't_friction', '2', ...
            't_locked', '3', 'transition_model', 'sdl.enum.transitionModel.timeConstant', ...
            'transition_time_constant', '0.1');
        add_block('fl_lib/Physical Signals/Sources/PS Step', [model '/E1'], 'step_time', '0.5', 'final_value', '1');
        add_block('fl_lib/Physical Signals/Sources/PS Step', [model '/E2'], 'step_time', '3', 'final_value', '-1');
        add_block('fl_lib/Physical Signals/Functions/PS Add', [model '/E']);
        link(model, ports(model, 'E1').RConn(1), ports(model, 'E').LConn(1));
        link(model, ports(model, 'E2').RConn(1), ports(model, 'E').LConn(2));
        link(model, ports(model, 'E').RConn(1), ports(model, 'Clutch').LConn(1));
        link(model, ports(model, 'Clutch').LConn(2), b);
        link(model, ports(model, 'Clutch').RConn(1), f);
        add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '0.4'}, f, ref);
        add_sine(model, 'tau', '0.5', '0', '3/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, b, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 1);
        add_sensor(model, rotational_sensor, 'SensF', f, ref, 2);
    case 'C3'
        add_block([R 'Inertia'], [model '/JH'], 'inertia', '0.2', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        add_block([R 'Inertia'], [model '/JR'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        h = ports(model, 'JH').LConn(1);
        r = ports(model, 'JR').LConn(1);
        add_two_port(model, sprintf('sdl_lib/Clutches/Unidirectional\nClutch'), 'Clutch', {}, h, r);
        add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '0.5'}, r, ref);
        add_sine(model, 'tau', '1.5', '0.5', '1', '0', 'N*m');
        add_source(model, torque_source, h, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensH', h, ref, 1);
        add_sensor(model, rotational_sensor, 'SensR', r, ref, 2);
    case 'C4'
        add_block([R 'Inertia'], [model '/JA'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '2', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        a = ports(model, 'JA').LConn(1);
        b = ports(model, 'JB').LConn(1);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '20'}, a, ref);
        add_block(sprintf('sdl_lib/Brakes & Detents/Rotational/Loaded-Contact\nRotational Friction'), ...
            [model '/Friction'], 'r_eff', '1', 'r_eff_unit', 'm', 'mu_static', '0.3', 'mu_coulomb', '0.2', ...
            'force_min', '1', 'mu_visc', '0.1');
        add_sine(model, 'N', '5', '10', '3/(2*pi)', '0', 'N');
        link(model, ports(model, 'N').RConn(1), ports(model, 'Friction').LConn(1));
        link(model, ports(model, 'Friction').LConn(2), a);
        link(model, ports(model, 'Friction').RConn(1), b);
        add_sine(model, 'tau', '6', '0', '1.5/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, b, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensA', a, ref, 1);
        add_sensor(model, rotational_sensor, 'SensB', b, ref, 2);
    case 'C4T'
        add_block([T 'Mass'], [model '/MA'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
        add_block([T 'Mass'], [model '/MB'], 'mass', '2', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
        a = ports(model, 'MA').LConn(1);
        b = ports(model, 'MB').LConn(1);
        add_two_port(model, [T 'Translational Spring'], 'K', {'spr_rate', '20'}, a, ref);
        add_block(sprintf('sdl_lib/Brakes & Detents/Translational/Loaded-Contact\nTranslational\nFriction'), ...
            [model '/Friction'], 'mu_static', '0.3', 'mu_coulomb', '0.2', 'force_min', '1', 'mu_visc', '0.1');
        add_sine(model, 'N', '5', '10', '3/(2*pi)', '0', 'N');
        link(model, ports(model, 'N').RConn(1), ports(model, 'Friction').LConn(1));
        link(model, ports(model, 'Friction').LConn(2), a);
        link(model, ports(model, 'Friction').RConn(1), b);
        add_sine(model, 'force', '6', '0', '1.5/(2*pi)', '0', 'N');
        add_source(model, 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', b, ref, 'force');
        add_sensor(model, translational_sensor, 'SensA', a, ref, 1);
        add_sensor(model, translational_sensor, 'SensB', b, ref, 2);
    case 'C5'
        add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.5', 'w_specify', 'on', 'w_priority', 'High', 'w', '3');
        add_block([R 'Inertia'], [model '/JC'], 'inertia', '1', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        a = ports(model, 'JA').LConn(1);
        c = ports(model, 'JC').LConn(1);
        add_block(sprintf('sdl_lib/Brakes & Detents/Rotational/Loaded-Contact\nRotational Friction'), ...
            [model '/Brake'], 'geometry_model', 'sdl.enum.friction_geometry.annular', 'd_o', '0.15', ...
            'd_o_unit', 'm', 'd_i', '0.1', 'd_i_unit', 'm', 'mu_static', '0.35', 'mu_coulomb', '0.3', 'force_min', '1');
        add_sine(model, 'N', '50', '50', '0.25', '-pi/2', 'N');
        link(model, ports(model, 'N').RConn(1), ports(model, 'Brake').LConn(1));
        link(model, ports(model, 'Brake').LConn(2), a);
        link(model, ports(model, 'Brake').RConn(1), c);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '10'}, c, ref);
        add_two_port(model, [R 'Rotational Damper'], 'D', {'D', '0.5'}, c, ref);
        add_sine(model, 'tau', '1.2', '0', '2/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_sensor(model, rotational_sensor, 'SensA', a, ref, 1);
        add_sensor(model, rotational_sensor, 'SensC', c, ref, 2);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
