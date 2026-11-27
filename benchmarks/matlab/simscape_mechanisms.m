function model = simscape_mechanisms(output_folder, build_name)
% 작업 021: 선형 기구 블록(기어 상자, 지렛대, 바퀴-축, Driveline Simple Gear, Rack & Pinion)의 작은 모델을
% Simscape로 풀어 CSV로 쓴다 (교차 확인용 기준).
% 사용: simscape_mechanisms()              -> benchmarks/data/simscape_mechanisms_<이름>.csv
%       simscape_mechanisms(output_folder) -> 그 폴더에 같은 이름으로
% 모델 (모두 0에서 시작, 원천 값은 t = 0부터 일정). 운동 센서는 "출력" 물체와 기준 사이에 있다.
%   G1 토크 0.1 N*m -> 관성 J_S 0.01 - 기어 상자(ratio 5, S - O) - 관성 J_O 0.2, O에 회전 스프링 2와 감쇠기 0.05.
%      토크 센서는 J_S 절점과 기어 S 포트 사이. 출력 = O
%   L1 지렛대 arm_AC 0.1 m, arm_BC 0.3 m. A: 질량 1 kg + 힘 1 N. B: 질량 2 kg + 스프링 100 N/m.
%      C: 질량 0.5 kg + 감쇠기 3 N*s/m. 힘 센서는 지렛대 C 포트와 C 질량 사이. 출력 = C
%   W1 바퀴-축 R 0.05 m (orientation positive). A: 토크 0.2 N*m + 관성 0.001. P: 질량 2 kg + 감쇠기 4 N*s/m
%      + 스프링 30 N/m. 힘 센서는 바퀴 P 포트와 P 질량 사이. 출력 = P
%   W2 W1과 같고 orientation negative
%   S1 Simple Gear (ratio 2, 반대 방향, 점성 마찰 [0.002 0.003]). B: 토크 0.1 + 관성 0.01. F: 관성 0.05
%      + 회전 스프링 1. 토크 센서는 F 포트와 F 관성 사이. 출력 = F
%   S2 S1과 같고 같은 방향, 점성 마찰 [0 0]
%   P1 Rack & Pinion (반지름 50 mm, 방향 positive, 점성 마찰 P 0.001, R 0.5). 피니언: 토크 0.2 + 관성 0.001.
%      랙: 질량 1 kg + 스프링 50 N/m. 힘 센서는 R 포트와 랙 질량 사이. 출력 = 랙
%   P2 P1과 같고 방향 negative, 이 사이 수 20, 랙 이 간격 5 mm (반지름 100/(2 pi) mm), 점성 마찰 0
% 출력: 열 1 = t [s], 열 2 = 속도, 열 3 = 위치, 열 4 = 센서 힘·토크. 기록 시각 101개.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13.
% 모델만 만들기: model = simscape_mechanisms([], 'G1') -> 풀지 않고 모델 이름을 돌려준다 (속도 비교용).

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'G1', 2; 'L1', 1; 'W1', 1; 'W2', 1; 'S1', 2; 'S2', 2; 'P1', 1; 'P2', 1};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_mechanisms_' name '.csv']), 'w');
    fprintf(file_id, 't_s,velocity,position,sensor\n');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

% 새 모델: 두 기준점(직선 TRef, 회전 RRef), 풀이기 설정, 출력 운동 센서(회전 또는 직선), 출력 3개.
function model = new_model(name, rotational_output)
model = ['mechanisms_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block(sprintf('fl_lib/Mechanical/Rotational Elements/Mechanical\nRotational Reference'), [model '/RRef']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/TRef']);
if rotational_output
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/Sensor']);
    reference = ports(model, 'RRef').LConn(1);
else
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor'), [model '/Sensor']);
    reference = ports(model, 'TRef').LConn(1);
end
add_block('nesl_utility/PS-Simulink Converter', [model '/V_out']);
add_block('nesl_utility/PS-Simulink Converter', [model '/P_out']);
add_block('simulink/Sinks/Out1', [model '/velocity'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/position'], 'Port', '2');
add_line(model, ports(model, 'Sensor').RConn(1), reference);
add_line(model, ports(model, 'Sensor').RConn(2), ports(model, 'V_out').LConn(1));
add_line(model, ports(model, 'Sensor').RConn(3), ports(model, 'P_out').LConn(1));
add_line(model, ports(model, 'V_out').Outport(1), ports(model, 'velocity').Inport(1));
add_line(model, ports(model, 'P_out').Outport(1), ports(model, 'position').Inport(1));
add_line(model, ports(model, 'Solver').RConn(1), reference);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

% 두 단자 소자: LConn(1) = R, RConn(1) = C. 한 단자 소자(질량, 관성): LConn(1).
function add_element(model, path, name, parameters, r_port, c_port)
add_block(path, [model '/' name], parameters{:});
h = ports(model, name);
add_line(model, h.LConn(1), r_port, 'autorouting', 'on');
if ~isempty(c_port)
    add_line(model, h.RConn(1), c_port, 'autorouting', 'on');
end
end

% 힘·토크 원천: LConn(1) = R (미는 쪽), RConn(1) = 신호, RConn(2) = C.
function add_source(model, name, rotational, value, r_port, c_port)
if rotational
    path = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
else
    path = 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source';
end
add_block(path, [model '/' name]);
add_block('simulink/Sources/Constant', [model '/' name '_value'], 'Value', num2str(value, 17));
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps']);
add_line(model, ports(model, [name '_value']).Outport(1), ports(model, [name '_ps']).Inport(1));
add_line(model, ports(model, [name '_ps']).RConn(1), ports(model, name).RConn(1));
add_line(model, ports(model, name).LConn(1), r_port, 'autorouting', 'on');
add_line(model, ports(model, name).RConn(2), c_port, 'autorouting', 'on');
end

% 힘·토크 센서: LConn(1) = R, RConn(1) = C, RConn(2) = 신호. 출력 3번으로 낸다.
function [r_port, c_port] = add_flow_sensor(model, rotational)
if rotational
    path = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor';
else
    path = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Force Sensor';
end
add_block(path, [model '/FlowSensor']);
add_block('nesl_utility/PS-Simulink Converter', [model '/F_out']);
add_block('simulink/Sinks/Out1', [model '/sensor'], 'Port', '3');
h = ports(model, 'FlowSensor');
add_line(model, h.RConn(2), ports(model, 'F_out').LConn(1));
add_line(model, ports(model, 'F_out').Outport(1), ports(model, 'sensor').Inport(1));
r_port = h.LConn(1);
c_port = h.RConn(1);
end

function model = build_case(name)
T = 'fl_lib/Mechanical/Translational Elements/';
R = 'fl_lib/Mechanical/Rotational Elements/';
rotational_output = any(strcmp(name, {'G1', 'S1', 'S2'}));
model = new_model(name, rotational_output);
rref = ports(model, 'RRef').LConn(1);
tref = ports(model, 'TRef').LConn(1);
out = ports(model, 'Sensor').LConn(1);
switch name
    case 'G1'
        add_block('fl_lib/Mechanical/Mechanisms/Gear Box', [model '/gear'], 'ratio', '5');
        g = ports(model, 'gear');
        add_block([R 'Inertia'], [model '/JS'], 'inertia', '0.01');
        js = ports(model, 'JS').LConn(1);
        [fr, fc] = add_flow_sensor(model, true);
        add_line(model, fr, js, 'autorouting', 'on');
        add_line(model, fc, g.LConn(1), 'autorouting', 'on');
        add_line(model, g.RConn(1), out, 'autorouting', 'on');
        add_element(model, [R 'Inertia'], 'JO', {'inertia', '0.2'}, out, []);
        add_element(model, [R 'Rotational Spring'], 'k', {'spr_rate', '2'}, out, rref);
        add_element(model, [R 'Rotational Damper'], 'd', {'D', '0.05'}, out, rref);
        add_source(model, 'src', true, 0.1, js, rref);
    case 'L1'
        add_block('fl_lib/Mechanical/Mechanisms/Lever', [model '/lever'], 'arm_AC', '0.1', 'arm_BC', '0.3');
        h = ports(model, 'lever');
        add_block([T 'Mass'], [model '/mA'], 'mass', '1');
        a = ports(model, 'mA').LConn(1);
        add_line(model, h.LConn(1), a, 'autorouting', 'on');
        add_source(model, 'src', false, 1, a, tref);
        add_block([T 'Mass'], [model '/mB'], 'mass', '2');
        b = ports(model, 'mB').LConn(1);
        add_line(model, h.LConn(2), b, 'autorouting', 'on');
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '100'}, b, tref);
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, h.RConn(1), fr, 'autorouting', 'on');
        add_line(model, fc, out, 'autorouting', 'on');
        add_element(model, [T 'Mass'], 'mC', {'mass', '0.5'}, out, []);
        add_element(model, [T 'Translational Damper'], 'd', {'D', '3'}, out, tref);
    case {'W1', 'W2'}
        if strcmp(name, 'W1')
            orientation = 'foundation.enum.DriveOrientation.Positive';
        else
            orientation = 'foundation.enum.DriveOrientation.Negative';
        end
        add_block('fl_lib/Mechanical/Mechanisms/Wheel and Axle', [model '/wheel'], 'R', '0.05', 'or', orientation);
        h = ports(model, 'wheel');
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.001');
        j = ports(model, 'J').LConn(1);
        add_line(model, h.LConn(1), j, 'autorouting', 'on');
        add_source(model, 'src', true, 0.2, j, rref);
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, h.RConn(1), fr, 'autorouting', 'on');
        add_line(model, fc, out, 'autorouting', 'on');
        add_element(model, [T 'Mass'], 'm', {'mass', '2'}, out, []);
        add_element(model, [T 'Translational Damper'], 'd', {'D', '4'}, out, tref);
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '30'}, out, tref);
    case {'S1', 'S2'}
        if strcmp(name, 'S1')
            direction = 'sdl.enum.shaftOutputDirection.opposite';
            viscous = '[0.002, 0.003]';
        else
            direction = 'sdl.enum.shaftOutputDirection.same';
            viscous = '[0, 0]';
        end
        add_block('sdl_lib/Gears/Simple Gear', [model '/gear'], 'ratio', '2', 'rotation_direction', direction, ...
            'mu_visc', viscous);
        h = ports(model, 'gear');
        add_block([R 'Inertia'], [model '/JB'], 'inertia', '0.01');
        jb = ports(model, 'JB').LConn(1);
        add_line(model, h.LConn(1), jb, 'autorouting', 'on');
        add_source(model, 'src', true, 0.1, jb, rref);
        [fr, fc] = add_flow_sensor(model, true);
        add_line(model, h.RConn(1), fr, 'autorouting', 'on');
        add_line(model, fc, out, 'autorouting', 'on');
        add_element(model, [R 'Inertia'], 'JF', {'inertia', '0.05'}, out, []);
        add_element(model, [R 'Rotational Spring'], 'k', {'spr_rate', '1'}, out, rref);
    case {'P1', 'P2'}
        path = sprintf('sdl_lib/Gears/Rotational-\nTranslational/Rack & Pinion');
        if strcmp(name, 'P1')
            parameters = {'param', 'sdl.enum.rackPinionParameters.radius', 'radius', '50', ...
                'rack_direction_sign', 'sdl.enum.pinionDirection.positive', 'mu_visc_P', '0.001', 'mu_visc_R', '0.5'};
        else
            parameters = {'param', 'sdl.enum.rackPinionParameters.tooth', 'n_teeth', '20', 'x_tooth', '5', ...
                'rack_direction_sign', 'sdl.enum.pinionDirection.negative', 'mu_visc_P', '0', 'mu_visc_R', '0'};
        end
        add_block(path, [model '/rack'], parameters{:});
        h = ports(model, 'rack');
        add_block([R 'Inertia'], [model '/J'], 'inertia', '0.001');
        j = ports(model, 'J').LConn(1);
        add_line(model, h.LConn(1), j, 'autorouting', 'on');
        add_source(model, 'src', true, 0.2, j, rref);
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, h.RConn(1), fr, 'autorouting', 'on');
        add_line(model, fc, out, 'autorouting', 'on');
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, out, []);
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '50'}, out, tref);
end
end
