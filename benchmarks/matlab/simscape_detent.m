function model = simscape_detent(output_folder, build_name)
% 작업 037: Simscape Driveline Rotational / Translational Detent의 시험 모델 N1, N2, N3을 풀어 CSV로 쓴다.
% 사용: simscape_detent()              -> benchmarks/data/simscape_detent_<이름>.csv
%       simscape_detent(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_detent([], 'N1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/037-detents/detent_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   N1 (5 s): 관성 0.001 kg m^2 (R, 처음 3 rad/s), Rotational Detent (R - 기준; peak 0.05 N m, 폭 20 deg,
%      같은 간격 노치 3개, 점성 0.0005 N m s/rad, 마찰 비 0.05, 문턱 10 rpm, phi0 0).
%   N2 (5 s): 관성 0.002 (R), Rotational Detent (R - 기준; 표 기본값, smooth 보간, 각 벡터 [-40 0 30 85] deg,
%      점성 0.01, 마찰 비 0.02, 문턱 10 rpm, phi0 0), 비틀림 스프링 0.3 N m/rad (R - 기준), 토크 0.4 sin(2t) N m -> R.
%   N3 (5 s): 질량 0.2 kg (R), Translational Detent (R - 기준; peak 10 N, 폭 30 mm, 점성 0.1 N s/m, 마찰 비 0.01,
%      문턱 0.05 m/s, 처음 위치 -20 mm), 직선 스프링 100 N/m (R - 기준), 힘 12 sin(2t) N -> R.
%   Detent 포트: LConn(1) = R, RConn(1) = C. 출력: 운동 센서 [속도, 위치].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, MaxStep auto. 기록 시각 101개.

model = '';
names = {'N1', 'N2', 'N3'};
stop_s = struct('N1', 5, 'N2', 5, 'N3', 5);
headers = struct('N1', 't_s,w,angle', 'N2', 't_s,w,angle', 'N3', 't_s,v,x');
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
    file_id = fopen(fullfile(output_folder, ['simscape_detent_' name '.csv']), 'w');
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

function add_motion_sensor(model, path, port, ref)
add_block(path, [model '/Sens']);
link(model, ports(model, 'Sens').LConn(1), port);
link(model, ports(model, 'Sens').RConn(1), ref);
add_output(model, ports(model, 'Sens').RConn(2), 1);
add_output(model, ports(model, 'Sens').RConn(3), 2);
end

function model = build_case(name)
model = ['detent_' name];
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
translational_sensor = sprintf('%sIdeal Translational\nMotion Sensor', S);
torque_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
force_source = 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source';
rotational_detent = 'sdl_lib/Brakes & Detents/Rotational/Rotational Detent';
translational_detent = 'sdl_lib/Brakes & Detents/Translational/Translational Detent';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
if strcmp(name, 'N3')
    add_block([T 'Mechanical Translational Reference'], [model '/Ref']);
else
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
end
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'N1'
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.001', 'w_specify', 'on', 'w_priority', 'High', 'w', '3');
        a = ports(model, 'J').LConn(1);
        add_two_port(model, rotational_detent, 'D', {'peak_torque', '0.05', 'width', '20', 'num_detents', '3', ...
            'mu_visc', '0.0005', 'friction_ratio', '0.05'}, a, ref);
        add_motion_sensor(model, rotational_sensor, a, ref);
    case 'N2'
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.002', 'w_specify', 'on', 'w_priority', 'High', 'w', '0');
        a = ports(model, 'J').LConn(1);
        add_two_port(model, rotational_detent, 'D', {'parameterization', 'sdl.enum.rotationalDetentParameterization.tlu', ...
            'interp_method', 'simscape.enum.interpolation.smooth', 'spacing_parameterization', 'sdl.enum.detentSpacing.vector', ...
            'spacing_vector', '[-40, 0, 30, 85]', 'mu_visc', '0.01', 'friction_ratio', '0.02'}, a, ref);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '0.3'}, a, ref);
        add_sine(model, 'tau', '0.4', '0', '2/(2*pi)', '0', 'N*m');
        add_source(model, torque_source, a, ref, 'tau');
        add_motion_sensor(model, rotational_sensor, a, ref);
    case 'N3'
        add_block([T 'Mass'], [model '/M'], 'mass', '0.2', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
        a = ports(model, 'M').LConn(1);
        add_two_port(model, translational_detent, 'D', {'peak_force', '10', 'width', '30', 'mu_visc', '0.1', ...
            'friction_ratio', '0.01', 'v_thr', '0.05', 'init_pos', '-20'}, a, ref);
        add_two_port(model, [T 'Translational Spring'], 'K', {'spr_rate', '100'}, a, ref);
        add_sine(model, 'F', '12', '0', '2/(2*pi)', '0', 'N');
        add_source(model, force_source, a, ref, 'F');
        add_motion_sensor(model, translational_sensor, a, ref);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
