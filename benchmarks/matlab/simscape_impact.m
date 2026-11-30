function model = simscape_impact(output_folder, build_name)
% 작업 031: Simscape Foundation Hard Stop의 instantaneous impact (mode chart) 시험 모델 I1, I2, I3을 풀어 CSV로 쓴다.
% 사용: simscape_impact()              -> benchmarks/data/simscape_impact_<이름>.csv
%       simscape_impact(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_impact([], 'I1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/031-impact/impact_prototype.jl의 build와 같은 블록, 같은 매개변수):
%   I1 (6 s): 질량 1 kg (a), 직선 Hard Stop impact (a-기준, 경계 +-0.1 m, 반발 계수 0.7, 정지 속도 0.001 m/s,
%      떨어짐 힘 0.001 N), 힘 원천 2 cos(pi t/8) [N] -> a. 위 벽에서 튀다가 멈추고 (접촉), 힘이 바뀌면 떨어진다.
%   I2 (3 s): 질량 1 kg (a, 처음 속도 1 m/s), 직선 Hard Stop impact (a-기준, +-0.1 m, 반발 0.5), 직선 스프링
%      100 N/m (a-b), 질량 0.5 kg (b). 충돌은 a에만 충격량을 준다 (스프링은 충격량을 전하지 않는다).
%   I3 (7 s): 관성 0.01 kg m^2 (a, 처음 각속도 2 rad/s), 회전 Hard Stop impact (a-기준, +-0.1 rad, 반발 0.5,
%      정지 속도 0.1 rad/s), 토크 원천 -0.01 + 0.005 sin(2 pi t) N m (a, 늘 음수: 아래 벽으로 민다), 기어 상자 (S = a, O = c, ratio 2),
%      관성 0.02 kg m^2 (c, 처음 각속도 1 rad/s = 2/2:
%      기어와 맞는 값을 주지 않으면 Simscape 초기화가 a의 처음 값을 1.6으로 바꾼다). 충격량이 기어로 두 관성에 나뉜다.
%      튀다가 아래 벽에서 접촉에 머문다 (접촉과 기어의 숨은 제약 두 개).
%   I4 (3 s): 질량 1 kg (a, 처음 속도 1 m/s)과 질량 2 kg (b) 사이의 직선 Hard Stop impact (R = a, C = b, +-0.1 m,
%      반발 0.6), 직선 스프링 20 N/m (b-기준). 충격량이 두 질량에 나뉜다 (충돌 순간 m_a v_a + m_b v_b가 보존된다).
%   출력: I1 [v, x], I2 [v_a, x_a, v_b], I3 [w_a, angle_a, w_c], I4 [v_a, v_b, x_rel] (운동 센서, 처음 위치 0).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
names = {'I1', 'I2', 'I3', 'I4'};
stop_s = struct('I1', 6, 'I2', 3, 'I3', 7, 'I4', 3);
headers = struct('I1', 't_s,v,x', 'I2', 't_s,v_a,x_a,v_b', 'I3', 't_s,w_a,angle_a,w_c', 'I4', 't_s,v_a,v_b,x_rel');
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
    file_id = fopen(fullfile(output_folder, ['simscape_impact_' name '.csv']), 'w');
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

function model = build_case(name)
model = ['impact_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
T = 'fl_lib/Mechanical/Translational Elements/';
R = 'fl_lib/Mechanical/Rotational Elements/';
S = 'fl_lib/Mechanical/Mechanical Sensors/';
rotational = strcmp(name, 'I3');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
if rotational
    add_block([R 'Mechanical Rotational Reference'], [model '/Ref']);
else
    add_block([T 'Mechanical Translational Reference'], [model '/Ref']);
end
ref = ports(model, 'Ref').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
switch name
    case 'I1'
        add_block([T 'Mass'], [model '/M'], 'mass', '1');
        a = ports(model, 'M').LConn(1);
        add_two_port(model, [T 'Translational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.modechart', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'coeff_rest', '0.7', 'v_tol', '0.001', 'f_tol', '0.001'}, a, ref);
        add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/Src']);
        add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/sig'], 'amplitude', '2', ...
            'amplitude_unit', 'N', 'frequency_SI', '1/16', 'phase', 'pi/2');
        link(model, ports(model, 'sig').RConn(1), ports(model, 'Src').RConn(1));
        link(model, ports(model, 'Src').LConn(1), a);
        link(model, ports(model, 'Src').RConn(2), ref);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensA']);
        link(model, ports(model, 'SensA').LConn(1), a);
        link(model, ports(model, 'SensA').RConn(1), ref);
        add_output(model, ports(model, 'SensA').RConn(2), 1);
        add_output(model, ports(model, 'SensA').RConn(3), 2);
    case 'I2'
        add_block([T 'Mass'], [model '/MA'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '1');
        add_block([T 'Mass'], [model '/MB'], 'mass', '0.5');
        a = ports(model, 'MA').LConn(1);
        b = ports(model, 'MB').LConn(1);
        add_two_port(model, [T 'Translational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.modechart', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'coeff_rest', '0.5', 'v_tol', '0.001', 'f_tol', '0.001'}, a, ref);
        add_two_port(model, [T 'Translational Spring'], 'K', {'spr_rate', '100'}, a, b);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensA']);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensB']);
        link(model, ports(model, 'SensA').LConn(1), a);
        link(model, ports(model, 'SensA').RConn(1), ref);
        link(model, ports(model, 'SensB').LConn(1), b);
        link(model, ports(model, 'SensB').RConn(1), ref);
        add_output(model, ports(model, 'SensA').RConn(2), 1);
        add_output(model, ports(model, 'SensA').RConn(3), 2);
        add_output(model, ports(model, 'SensB').RConn(2), 3);
    case 'I3'
        add_block([R 'Inertia'], [model '/JA'], 'inertia', '0.01', 'w_specify', 'on', 'w_priority', 'High', 'w', '2');
        add_block([R 'Inertia'], [model '/JC'], 'inertia', '0.02', 'w_specify', 'on', 'w_priority', 'High', 'w', '1');
        a = ports(model, 'JA').LConn(1);
        c = ports(model, 'JC').LConn(1);
        add_two_port(model, [R 'Rotational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.modechart', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'coeff_rest', '0.5', 'w_tol', '0.1', 'trq_tol', '0.001'}, a, ref);
        add_block('fl_lib/Mechanical/Mechanisms/Gear Box', [model '/Gear'], 'ratio', '2');
        add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Src']);
        add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/tau'], 'amplitude', '0.005', ...
            'amplitude_unit', 'N*m', 'bias', '-0.01', 'bias_unit', 'N*m', 'frequency_SI', '1');
        link(model, ports(model, 'tau').RConn(1), ports(model, 'Src').RConn(1));
        link(model, ports(model, 'Src').LConn(1), a);
        link(model, ports(model, 'Src').RConn(2), ref);
        link(model, ports(model, 'Gear').LConn(1), a);
        link(model, ports(model, 'Gear').RConn(1), c);
        add_block(sprintf('%sIdeal Rotational\nMotion Sensor', S), [model '/SensA']);
        add_block(sprintf('%sIdeal Rotational\nMotion Sensor', S), [model '/SensC']);
        link(model, ports(model, 'SensA').LConn(1), a);
        link(model, ports(model, 'SensA').RConn(1), ref);
        link(model, ports(model, 'SensC').LConn(1), c);
        link(model, ports(model, 'SensC').RConn(1), ref);
        add_output(model, ports(model, 'SensA').RConn(2), 1);
        add_output(model, ports(model, 'SensA').RConn(3), 2);
        add_output(model, ports(model, 'SensC').RConn(2), 3);
    case 'I4'
        add_block([T 'Mass'], [model '/MA'], 'mass', '1', 'v_specify', 'on', 'v_priority', 'High', 'v', '1');
        add_block([T 'Mass'], [model '/MB'], 'mass', '2', 'v_specify', 'on', 'v_priority', 'High', 'v', '0');
        a = ports(model, 'MA').LConn(1);
        b = ports(model, 'MB').LConn(1);
        add_two_port(model, [T 'Translational Hard Stop'], 'Stop', {'model', 'simscape.enum.hardstop.modechart', ...
            'upper_bnd', '0.1', 'lower_bnd', '-0.1', 'coeff_rest', '0.6', 'v_tol', '0.001', 'f_tol', '0.001'}, a, b);
        add_two_port(model, [T 'Translational Spring'], 'K', {'spr_rate', '20'}, b, ref);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensA']);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensB']);
        add_block(sprintf('%sIdeal Translational\nMotion Sensor', S), [model '/SensR']);
        link(model, ports(model, 'SensA').LConn(1), a);
        link(model, ports(model, 'SensA').RConn(1), ref);
        link(model, ports(model, 'SensB').LConn(1), b);
        link(model, ports(model, 'SensB').RConn(1), ref);
        link(model, ports(model, 'SensR').LConn(1), a);
        link(model, ports(model, 'SensR').RConn(1), b);
        add_output(model, ports(model, 'SensA').RConn(2), 1);
        add_output(model, ports(model, 'SensB').RConn(2), 2);
        add_output(model, ports(model, 'SensR').RConn(3), 3);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
