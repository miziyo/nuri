function model = simscape_actuator(output_folder, build_name)
% 작업 025: Simscape Foundation Reluctance Force Actuator의 솔레노이드 모델을 풀어 CSV로 쓴다.
% 사용: simscape_actuator()              -> benchmarks/data/simscape_actuator_<이름>.csv
%       simscape_actuator(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_actuator([], 'A1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (A1, A2 공통): 전기 - 직류 12 V - 저항 5 Ohm - 전류 센서 - 전자기 변환기 (Nw 200, n = 전기 기준).
%   자기: 변환기 N = m1, S = 자기 기준. m1 - 자속 센서 - m2 - 구동기 (N = m2, S = m3) - m3
%   - 기본 릴럭턴스 1e5 (철심) - 자기 기준.
%   기계: 구동기 R = 전기자 절점 a, C = 직선 기준. a에 질량 0.01 kg, a - 스프링 k - 기준, a - 감쇠기 d - 기준.
%   구동기: x0 2 mm, xmin 1e-4 mm, CSA 1e-4 m^2, mur 1, 접촉 강성 1e6 N/m, 접촉 감쇠 500 N*s/m.
%   A1 스프링 k = 5e4 N/m, 감쇠기 d = 50 N*s/m (간격이 닫히지 않는다), 5 ms.
%   A2 스프링 k = 2e3 N/m, 감쇠기 d = 5 N*s/m (간격이 닫혀 접촉한다), 10 ms.
% 출력: 열 1 = t [s], 열 2 = 전류 [A], 열 3 = 자속 센서 [Wb], 열 4 = 전기자 위치 [m] (운동 센서, 처음 0).
% 기록 시각 101개. 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'A1', 5e-3; 'A2', 1e-2};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_actuator_' name '.csv']), 'w');
    fprintf(file_id, 't_s,current,flux,position\n');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function connect_ports(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function model = build_case(name)
switch name
    case 'A1'
        spring_N_m = 5e4;
        damper_N_s_m = 50;
    case 'A2'
        spring_N_m = 2e3;
        damper_N_s_m = 5;
    otherwise
        error('unknown actuator case %s', name);
end
model = ['actuator_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
M = 'fl_lib/Magnetic/';
T = 'fl_lib/Mechanical/Translational Elements/';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([M 'Magnetic Elements/Magnetic Reference'], [model '/MRef']);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/ERef']);
add_block([T 'Mechanical Translational Reference'], [model '/TRef']);
mref = ports(model, 'MRef').LConn(1);
eref = ports(model, 'ERef').LConn(1);
tref = ports(model, 'TRef').LConn(1);
connect_ports(model, ports(model, 'Solver').RConn(1), mref);
labels = {'current', 'flux', 'position'};
for k = 1:3
    add_block('nesl_utility/PS-Simulink Converter', [model '/out' num2str(k) '_ps']);
    add_block('simulink/Sinks/Out1', [model '/' labels{k}], 'Port', num2str(k));
    connect_ports(model, ports(model, ['out' num2str(k) '_ps']).Outport(1), ports(model, labels{k}).Inport(1));
end
% 전기 쪽 (전류 센서: LConn(1) = +, RConn(1) = 신호, RConn(2) = -).
add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', [model '/V'], 'v0', '12');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R'], 'R', '5');
add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', [model '/I']);
add_block([M 'Magnetic Elements/Electromagnetic Converter'], [model '/Coil'], 'Nw', '200');
v = ports(model, 'V'); r = ports(model, 'R'); i = ports(model, 'I'); coil = ports(model, 'Coil');
connect_ports(model, v.LConn(1), r.LConn(1));
connect_ports(model, v.RConn(1), eref);
connect_ports(model, r.RConn(1), i.LConn(1));
connect_ports(model, i.RConn(2), coil.LConn(1));
connect_ports(model, i.RConn(1), ports(model, 'out1_ps').LConn(1));
connect_ports(model, coil.LConn(2), eref);
% 자기 쪽 (자속 센서: LConn(1) = N, RConn(1) = 신호, RConn(2) = S).
add_block([M 'Magnetic Sensors/Flux Sensor'], [model '/Flux']);
flux = ports(model, 'Flux');
connect_ports(model, coil.RConn(1), flux.LConn(1));
connect_ports(model, coil.RConn(2), mref);
connect_ports(model, flux.RConn(1), ports(model, 'out2_ps').LConn(1));
% 구동기 포트: LConn(1) = N, RConn(1) = S, LConn(2) = R, RConn(2) = C (Simscape 기록으로 확인).
add_block([M 'Magnetic Elements/Reluctance Force Actuator'], [model '/Act'], 'x0', '2', 'xmin', '1e-4', ...
    'CSA', '1e-4', 'mur', '1', 'K_contact', '1e6', 'D_contact', '500');
act = ports(model, 'Act');
connect_ports(model, flux.RConn(2), act.LConn(1));
add_block([M 'Magnetic Elements/Fundamental Reluctance'], [model '/Core'], 'R', '1e5');
core = ports(model, 'Core');
connect_ports(model, act.RConn(1), core.LConn(1));
connect_ports(model, core.RConn(1), mref);
% 기계 쪽.
add_block([T 'Mass'], [model '/Mass'], 'mass', '0.01');
add_block([T 'Translational Spring'], [model '/Spring'], 'spr_rate', num2str(spring_N_m, 17));
add_block([T 'Translational Damper'], [model '/Damper'], 'D', num2str(damper_N_s_m, 17));
add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor'), [model '/Motion']);
armature = act.LConn(2);
connect_ports(model, act.RConn(2), tref);
connect_ports(model, ports(model, 'Mass').LConn(1), armature);
connect_ports(model, ports(model, 'Spring').LConn(1), armature);
connect_ports(model, ports(model, 'Spring').RConn(1), tref);
connect_ports(model, ports(model, 'Damper').LConn(1), armature);
connect_ports(model, ports(model, 'Damper').RConn(1), tref);
motion = ports(model, 'Motion');
connect_ports(model, motion.LConn(1), armature);
connect_ports(model, motion.RConn(1), tref);
connect_ports(model, motion.RConn(3), ports(model, 'out3_ps').LConn(1));
add_block('simulink/Sinks/Terminator', [model '/v_unused']);
add_block('nesl_utility/PS-Simulink Converter', [model '/v_ps']);
connect_ports(model, motion.RConn(2), ports(model, 'v_ps').LConn(1));
connect_ports(model, ports(model, 'v_ps').Outport(1), ports(model, 'v_unused').Inport(1));
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
