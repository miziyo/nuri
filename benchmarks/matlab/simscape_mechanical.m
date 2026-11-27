function model = simscape_mechanical(output_folder, build_name)
% 작업 020: 기계 직선·회전 블록마다 작은 모델 M1~M7, R1~R3를 Simscape로 풀어 CSV로 쓴다 (교차 확인용 기준).
% 사용: simscape_mechanical()              -> benchmarks/data/simscape_mechanical_<이름>.csv
%       simscape_mechanical(output_folder) -> 그 폴더에 같은 이름으로
% 모델 (모두 0에서 시작, 힘·토크는 t = 0부터 일정):
%   M1 힘 1 N -> 질량 1 kg (MSL SignConvention: t = 1 s에서 v = 1, x = 0.5)
%   M2 힘 10 N -> 질량 2 kg, 스프링 800 N/m와 감쇠기 8 N*s/m가 질량-기준 사이. 힘 센서는 스프링과 직렬
%   M3 질량 1 kg, 스프링 1e4 N/m (처음 변형 0.01 m), 감쇠기 10 N*s/m, 힘 없음 (자유 진동)
%   M4 질량 1 kg과 3 kg이 같은 절점 (종속 상태), 스프링 400 N/m, 감쇠기 4 N*s/m, 힘 2 N
%   M5 기준 - 스프링 300 N/m - 절점 n (질량 없음) - 스프링 600 N/m - 질량 1 kg, 감쇠기 2 N*s/m, 힘 1 N.
%      힘 센서는 기준 쪽 스프링과 직렬
%   M6 질량 1 kg, 관성기(inerter) 0.5 kg가 질량-기준 사이, 스프링 100 N/m, 힘 1 N
%   R1 토크 0.1 N*m -> 관성 0.02 kg*m^2, 회전 스프링 5 N*m/rad, 회전 감쇠기 0.01 N*m*s/rad. 토크 센서는 스프링과 직렬
%   R2 토크 0.05 N*m -> 관성 J1 0.01, J1 - (회전 스프링 2 ‖ 회전 감쇠기 0.005) - J2 0.03 (J2는 자유). 센서는 J2, 토크 센서는 스프링과 직렬
%   M7 속도 원천 0.5 m/s (절점 a) - (스프링 200 N/m ‖ 감쇠기 5 N*s/m) - 질량 1 kg. 힘 센서는 a와 스프링 사이 (스프링과 직렬)
%   R3 각속도 원천 2 rad/s (절점 a) - 회전 스프링 1 N*m/rad - 관성 0.01 kg*m^2. 관성-기준 사이에 회전 관성기 0.02 kg*m^2와
%      회전 감쇠기 0.01 N*m*s/rad. 토크 센서는 a와 스프링 사이 (종속 상태 1개: 관성과 관성기의 각속도)
% 출력: 열 1 = t [s], 열 2 = 속도 [m/s 또는 rad/s], 열 3 = 위치 [m 또는 rad], 열 4 = 센서 힘·토크 (없으면 0). 기록 시각 101개.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13.
% 모델만 만들기: model = simscape_mechanical([], 'M5') -> 풀지 않고 모델 이름을 돌려준다 (속도 비교용).

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'M1', 1; 'M2', 1; 'M3', 0.2; 'M4', 1; 'M5', 1; 'M6', 1; 'M7', 1; 'R1', 2; 'R2', 2; 'R3', 2};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    if size(data, 2) == 3
        data = [data, zeros(size(data, 1), 1)];
    end
    file_id = fopen(fullfile(output_folder, ['simscape_mechanical_' name '.csv']), 'w');
    fprintf(file_id, 't_s,velocity,position,sensor\n');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = new_model(name, rotational)
model = ['mechanical_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
if rotational
    add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/Sensor']);
else
    add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/Ref']);
    add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor'), [model '/Sensor']);
end
add_block('nesl_utility/PS-Simulink Converter', [model '/V_out']);
add_block('nesl_utility/PS-Simulink Converter', [model '/P_out']);
add_block('simulink/Sinks/Out1', [model '/velocity'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/position'], 'Port', '2');
add_line(model, ports(model, 'Sensor').RConn(1), ports(model, 'Ref').LConn(1));
add_line(model, ports(model, 'Sensor').RConn(2), ports(model, 'V_out').LConn(1));
add_line(model, ports(model, 'Sensor').RConn(3), ports(model, 'P_out').LConn(1));
add_line(model, ports(model, 'V_out').Outport(1), ports(model, 'velocity').Inport(1));
add_line(model, ports(model, 'P_out').Outport(1), ports(model, 'position').Inport(1));
add_line(model, ports(model, 'Solver').RConn(1), ports(model, 'Ref').LConn(1));
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function reference = ref_port(model)
reference = ports(model, 'Ref').LConn(1);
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

% 힘·토크·속도 원천: LConn(1) = R (미는 쪽), RConn(1) = 신호, RConn(2) = C.
% kind = 'flow' (힘·토크, 기본) 또는 'across' (속도·각속도).
function add_source(model, rotational, value, r_port, c_port, kind)
if nargin < 6
    kind = 'flow';
end
if strcmp(kind, 'across') && rotational
    path = sprintf('fl_lib/Mechanical/Mechanical Sources/Ideal Angular\nVelocity Source');
elseif strcmp(kind, 'across')
    path = sprintf('fl_lib/Mechanical/Mechanical Sources/Ideal Translational\nVelocity Source');
elseif rotational
    path = 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source';
else
    path = 'fl_lib/Mechanical/Mechanical Sources/Ideal Force Source';
end
add_block(path, [model '/Source']);
add_block('simulink/Sources/Constant', [model '/value'], 'Value', num2str(value, 17));
add_block('nesl_utility/Simulink-PS Converter', [model '/to_ps']);
add_line(model, ports(model, 'value').Outport(1), ports(model, 'to_ps').Inport(1));
add_line(model, ports(model, 'to_ps').RConn(1), ports(model, 'Source').RConn(1));
add_line(model, ports(model, 'Source').LConn(1), r_port, 'autorouting', 'on');
add_line(model, ports(model, 'Source').RConn(2), c_port, 'autorouting', 'on');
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
rotational = name(1) == 'R';
model = new_model(name, rotational);
ref = ref_port(model);
sensor = ports(model, 'Sensor').LConn(1);
switch name
    case 'M1'
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, sensor, []);
        add_source(model, false, 1, sensor, ref);
    case 'M2'
        add_element(model, [T 'Mass'], 'm', {'mass', '2'}, sensor, []);
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, fr, sensor, 'autorouting', 'on');
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '800'}, fc, ref);
        add_element(model, [T 'Translational Damper'], 'd', {'D', '8'}, sensor, ref);
        add_source(model, false, 10, sensor, ref);
    case 'M3'
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, sensor, []);
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '1e4', 'x_specify', 'on', 'x_priority', 'High', 'x', '0.01'}, sensor, ref);
        add_element(model, [T 'Translational Damper'], 'd', {'D', '10'}, sensor, ref);
    case 'M4'
        add_element(model, [T 'Mass'], 'm1', {'mass', '1'}, sensor, []);
        add_element(model, [T 'Mass'], 'm2', {'mass', '3'}, sensor, []);
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '400'}, sensor, ref);
        add_element(model, [T 'Translational Damper'], 'd', {'D', '4'}, sensor, ref);
        add_source(model, false, 2, sensor, ref);
    case 'M5'
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, sensor, []);
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, fc, ref, 'autorouting', 'on');
        add_element(model, [T 'Translational Spring'], 'k1', {'spr_rate', '300'}, fr, []);
        add_element(model, [T 'Translational Spring'], 'k2', {'spr_rate', '600'}, sensor, ports(model, 'k1').RConn(1));
        add_element(model, [T 'Translational Damper'], 'd', {'D', '2'}, sensor, ref);
        add_source(model, false, 1, sensor, ref);
    case 'M6'
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, sensor, []);
        add_element(model, [T 'Translational Inerter'], 'b', {'B', '0.5'}, sensor, ref);
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '100'}, sensor, ref);
        add_source(model, false, 1, sensor, ref);
    case 'R1'
        add_element(model, [R 'Inertia'], 'J', {'inertia', '0.02'}, sensor, []);
        [fr, fc] = add_flow_sensor(model, true);
        add_line(model, fr, sensor, 'autorouting', 'on');
        add_element(model, [R 'Rotational Spring'], 'k', {'spr_rate', '5'}, fc, ref);
        add_element(model, [R 'Rotational Damper'], 'd', {'D', '0.01'}, sensor, ref);
        add_source(model, true, 0.1, sensor, ref);
    case 'R2'
        add_element(model, [R 'Inertia'], 'J2', {'inertia', '0.03'}, sensor, []);
        add_block([R 'Inertia'], [model '/J1'], 'inertia', '0.01');
        j1 = ports(model, 'J1').LConn(1);
        [fr, fc] = add_flow_sensor(model, true);
        add_line(model, fr, j1, 'autorouting', 'on');
        add_element(model, [R 'Rotational Spring'], 'k', {'spr_rate', '2'}, fc, sensor);
        add_element(model, [R 'Rotational Damper'], 'd', {'D', '0.005'}, j1, sensor);
        add_source(model, true, 0.05, j1, ref);
    case 'M7'
        add_element(model, [T 'Mass'], 'm', {'mass', '1'}, sensor, []);
        add_block([T 'Translational Damper'], [model '/d'], 'D', '5');
        a = ports(model, 'd').LConn(1);
        add_line(model, ports(model, 'd').RConn(1), sensor, 'autorouting', 'on');
        [fr, fc] = add_flow_sensor(model, false);
        add_line(model, fr, a, 'autorouting', 'on');
        add_element(model, [T 'Translational Spring'], 'k', {'spr_rate', '200'}, fc, sensor);
        add_source(model, false, 0.5, a, ref, 'across');
    case 'R3'
        add_element(model, [R 'Inertia'], 'J', {'inertia', '0.01'}, sensor, []);
        add_element(model, [R 'Rotational Inerter'], 'b', {'B', '0.02'}, sensor, ref);
        add_element(model, [R 'Rotational Damper'], 'd', {'D', '0.01'}, sensor, ref);
        [fr, fc] = add_flow_sensor(model, true);
        add_element(model, [R 'Rotational Spring'], 'k', {'spr_rate', '1'}, fc, sensor);
        add_source(model, true, 2, fr, ref, 'across');
end
end
