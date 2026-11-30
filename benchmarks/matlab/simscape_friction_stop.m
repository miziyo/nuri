function model = simscape_friction_stop(output_folder, build_name)
% 작업 030: Simscape Foundation 마찰 (Translational, Rotational Friction)과 Hard Stop (Translational, Rotational;
% smooth, full undamped, full damped) 시험 모델 F1, F2, H1, H2, H3을 풀어 CSV로 쓴다.
% 사용: simscape_friction_stop()              -> benchmarks/data/simscape_friction_stop_<이름>.csv
%       simscape_friction_stop(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_friction_stop([], 'F1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/030-friction-stop/friction_stop_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   F1 (4 s): 질량 1 kg (a), 직선 마찰 (a-기준, 기본값: 정지 25 N, 정지 속도 0.1 m/s, 쿨롱 20 N, 점성 100 N s/m),
%      직선 스프링 20 N/m (a-기준), 힘 원천 30 sin(pi t) [N] -> a.
%   F2 (4 s): 관성 0.01 kg m^2 (a), 회전 마찰 (정지 0.05 N m, 정지 속도 0.1 rad/s, 쿨롱 0.04 N m, 점성 0.001 N m s/rad),
%      회전 스프링 0.05 N m/rad, 토크 원천 0.06 sin(pi t) [N m] -> a.
%   H1 (1 s): 질량 1 kg (처음 속도 1 m/s), 직선 Hard Stop smooth (a-기준, 경계 +-0.1 m, 강성 1e6 N/m, 감쇠 150 N s/m,
%      전이 구간 1e-4 m).
%   H2 (2 s): 관성 0.01 kg m^2 (처음 각속도 2 rad/s), 회전 Hard Stop full undamped (경계 +-0.1 rad, 강성 100 N m/rad,
%      감쇠 0.01 N m s/rad), 토크 원천 0.02 sin(2 pi t) [N m].
%   H3 (4 s): 질량 1 kg, 직선 Hard Stop full damped (경계 +-0.1 m, 강성 1e4 N/m, 감쇠 50 N s/m), 직선 감쇠기 1 N s/m,
%      힘 원천 15 sin(pi t) [N].
%   출력 2개: 운동 센서 (a-기준)의 [속도, 위치 (처음 0)]. Hard Stop의 위치 상태도 처음 0이다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
names = {'F1', 'F2', 'H1', 'H2', 'H3'};
stop_s = struct('F1', 4, 'F2', 4, 'H1', 1, 'H2', 2, 'H3', 4);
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
    file_id = fopen(fullfile(output_folder, ['simscape_friction_stop_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', 't_s,v,x');
    fprintf(file_id, '%.17e,%.17e,%.17e\n', data');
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

function add_source(model, kind, amplitude, unit, frequency_Hz, node, ref)
% 원천: LConn(1) = R, RConn(1) = 신호, RConn(2) = C. 양의 값은 R 쪽 절점을 민다.
add_block(['fl_lib/Mechanical/Mechanical Sources/' kind], [model '/Src']);
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/sig'], 'amplitude', amplitude, ...
    'amplitude_unit', unit, 'frequency_SI', frequency_Hz);
link(model, ports(model, 'sig').RConn(1), ports(model, 'Src').RConn(1));
link(model, ports(model, 'Src').LConn(1), node);
link(model, ports(model, 'Src').RConn(2), ref);
end

function model = build_case(name)
model = ['friction_stop_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
T = 'fl_lib/Mechanical/Translational Elements/';
R = 'fl_lib/Mechanical/Rotational Elements/';
rotational = name(1) == 'F' && name(2) == '2' || strcmp(name, 'H2');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
if rotational
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
else
    add_block([T 'Mechanical Translational Reference'], [model '/Ref']);
end
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
% 물체: 한 단자 소자 LConn(1).
switch name
    case 'F1'
        add_block([T 'Mass'], [model '/M'], 'mass', '1');
    case 'F2'
        add_block([R 'Inertia'], [model '/M'], 'inertia', '0.01');
    case 'H1'
        add_block([T 'Mass'], [model '/M'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '1');
    case 'H2'
        add_block([R 'Inertia'], [model '/M'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', '2');
    case 'H3'
        add_block([T 'Mass'], [model '/M'], 'mass', '1');
end
a = ports(model, 'M').LConn(1);
switch name
    case 'F1'
        add_two_port(model, [T 'Translational Friction'], 'Fr', {}, a, ref);
        add_two_port(model, [T 'Translational Spring'], 'K', {'spr_rate', '20'}, a, ref);
        add_source(model, 'Ideal Force Source', '30', 'N', '0.5', a, ref);
    case 'F2'
        add_two_port(model, [R 'Rotational Friction'], 'Fr', {'brkwy_trq', '0.05', 'brkwy_vel', '0.1', ...
            'Col_trq', '0.04', 'visc_coef', '0.001'}, a, ref);
        add_two_port(model, [R 'Rotational Spring'], 'K', {'spr_rate', '0.05'}, a, ref);
        add_source(model, 'Ideal Torque Source', '0.06', 'N*m', '0.5', a, ref);
    case 'H1'
        add_two_port(model, [T 'Translational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.smooth', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'stiff_up', '1e6', 'stiff_low', '1e6', 'D_up', '150', ...
            'D_low', '150', 'transition', '1e-4', 'transition_unit', 'm'}, a, ref);
    case 'H2'
        add_two_port(model, [R 'Rotational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.fullundamped', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'stiff_up', '100', 'stiff_low', '100', 'D_up', '0.01', ...
            'D_low', '0.01'}, a, ref);
        add_source(model, 'Ideal Torque Source', '0.02', 'N*m', '1', a, ref);
    case 'H3'
        add_two_port(model, [T 'Translational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.fulldamped', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'stiff_up', '1e4', 'stiff_low', '1e4', 'D_up', '50', ...
            'D_low', '50'}, a, ref);
        add_two_port(model, [T 'Translational Damper'], 'D', {'D', '1'}, a, ref);
        add_source(model, 'Ideal Force Source', '15', 'N', '0.5', a, ref);
end
if rotational
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/Sens']);
else
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor'), [model '/Sens']);
end
link(model, ports(model, 'Sens').LConn(1), a);
link(model, ports(model, 'Sens').RConn(1), ref);
if rotational
    signal_ports = [ports(model, 'Sens').RConn(2), ports(model, 'Sens').RConn(3)];
else
    signal_ports = [ports(model, 'Sens').RConn(2), ports(model, 'Sens').RConn(3)];
end
for k = 1:2
    converter = ['out' num2str(k) '_ps'];
    add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
    add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
    link(model, signal_ports(k), ports(model, converter).LConn(1));
    link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
