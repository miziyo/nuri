function simscape_components(output_folder)
% 작업 017b: 기초 전기 블록마다 작은 회로 E1~E7을 Simscape로 풀어 CSV로 쓴다 (교차 확인용 기준).
% 사용: simscape_components()              -> benchmarks/data/simscape_components_E1.csv ... E7.csv
%       simscape_components(output_folder) -> 그 폴더에 같은 이름으로
% 회로와 매개변수는 docs/tasks/017b-electrical-network.md의 표와 같다.
%   E1 DC Voltage Source 2.5 V - Resistor 1 kOhm - Current Sensor - Capacitor (c 2.2 uF, r 47 Ohm, g 1e-4 S, vc 0.3 V)
%   E2 DC Voltage Source 1.5 V - Resistor 10 Ohm - Current Sensor - Inductor (l 4.7 mH, r 3.3 Ohm, g 1e-3 S, i_L 0.02 A)
%   E3 AC Voltage Source (3 V, 30 deg, 1 kHz) - 50 Ohm - Inductor 10 mH - Current Sensor - Capacitor 1 uF
%   E4 DC Current Source 3 mA -> node 1; node 1 - Capacitor 2 uF; node 1 - Current Sensor - Resistor 500 Ohm
%   E5 AC Current Source (2 mA, -45 deg, 500 Hz) -> node 1; Capacitor 1 uF; Current Sensor - Resistor 1 kOhm
%   E6 Ramp 1000 V/s -> Controlled Voltage Source - 1 kOhm - Current Sensor - Capacitor 1 uF
%   E7 Ramp 2 A/s -> Controlled Current Source -> node 1; Capacitor 2 uF; Current Sensor - Resistor 500 Ohm
%   r, g를 적지 않은 커패시터와 인덕터는 r = 0, g = 0. 처음 값을 적지 않은 상태는 0.
% 출력: 열 1 = t [s], 열 2 = 전류 센서 [A], 열 3 = 전압 센서 [V]. 기록 시각 101개.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13 (해석해와의 차이는 017b 명세의 표에 적는다).

if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {
    struct('name', 'E1', 'stop_s', 10e-3)
    struct('name', 'E2', 'stop_s', 5e-3)
    struct('name', 'E3', 'stop_s', 5e-3)
    struct('name', 'E4', 'stop_s', 5e-3)
    struct('name', 'E5', 'stop_s', 10e-3)
    struct('name', 'E6', 'stop_s', 5e-3)
    struct('name', 'E7', 'stop_s', 5e-3)
    };
for k = 1:numel(cases)
    item = cases{k};
    model = build_case(item.name);
    set_param(model, 'StopTime', num2str(item.stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', item.stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_components_' item.name '.csv']), 'w');
    fprintf(file_id, 't_s,current_A,voltage_V\n');
    fprintf(file_id, '%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = new_model(name)
model = ['components_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', [model '/A']);
add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', [model '/Vm']);
add_block('nesl_utility/PS-Simulink Converter', [model '/A_out']);
add_block('nesl_utility/PS-Simulink Converter', [model '/Vm_out']);
add_block('simulink/Sinks/Out1', [model '/current'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/voltage'], 'Port', '2');
h = @(n) get_param([model '/' n], 'PortHandles');
add_line(model, h('A').RConn(1), h('A_out').LConn(1));
add_line(model, h('Vm').RConn(1), h('Vm_out').LConn(1));
add_line(model, h('A_out').Outport(1), h('current').Inport(1));
add_line(model, h('Vm_out').Outport(1), h('voltage').Inport(1));
add_line(model, h('Solver').RConn(1), h('Ground').LConn(1));
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

% 포트: 두 단자 소자의 LConn(1) = +, RConn(1) = -.
% 센서와 제어 원천: LConn(1) = +, RConn(1) = 신호, RConn(2) = -.
function connect_plus_minus(model, element, plus_port, minus_port)
h = get_param([model '/' element], 'PortHandles');
add_line(model, h.LConn(1), plus_port, 'autorouting', 'on');
if isempty(minus_port)
    return
end
if numel(h.RConn) == 2
    add_line(model, h.RConn(2), minus_port, 'autorouting', 'on');
else
    add_line(model, h.RConn(1), minus_port, 'autorouting', 'on');
end
end

function port = plus_of(model, element)
h = get_param([model '/' element], 'PortHandles');
port = h.LConn(1);
end

function port = minus_of(model, element)
h = get_param([model '/' element], 'PortHandles');
if numel(h.RConn) == 2
    port = h.RConn(2);
else
    port = h.RConn(1);
end
end

function add_ramp_source(model, slope, kind)
add_block('simulink/Sources/Ramp', [model '/ramp'], 'slope', num2str(slope, 17), 'start', '0', 'InitialOutput', '0');
add_block('nesl_utility/Simulink-PS Converter', [model '/ramp_in']);
if strcmp(kind, 'voltage')
    add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', [model '/S']);
else
    add_block('fl_lib/Electrical/Electrical Sources/Controlled Current Source', [model '/S']);
end
h = @(n) get_param([model '/' n], 'PortHandles');
add_line(model, h('ramp').Outport(1), h('ramp_in').Inport(1));
add_line(model, h('ramp_in').RConn(1), h('S').RConn(1));
end

function model = build_case(name)
model = new_model(name);
ground = plus_of(model, 'Ground');
elements = 'fl_lib/Electrical/Electrical Elements/';
sources = 'fl_lib/Electrical/Electrical Sources/';
switch name
    case 'E1'
        add_block([sources 'DC Voltage Source'], [model '/S'], 'v0', '2.5');
        add_block([elements 'Resistor'], [model '/R'], 'R', '1e3');
        add_block([elements 'Capacitor'], [model '/C'], 'c', '2.2e-6', 'r', '47', 'g', '1e-4', ...
            'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0.3');
        series_chain(model, {'S', 'R', 'A', 'C'}, ground);
        connect_plus_minus(model, 'Vm', plus_of(model, 'C'), ground);
    case 'E2'
        add_block([sources 'DC Voltage Source'], [model '/S'], 'v0', '1.5');
        add_block([elements 'Resistor'], [model '/R'], 'R', '10');
        add_block([elements 'Inductor'], [model '/L'], 'l', '4.7e-3', 'r', '3.3', 'g', '1e-3', ...
            'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0.02');
        series_chain(model, {'S', 'R', 'A', 'L'}, ground);
        connect_plus_minus(model, 'Vm', plus_of(model, 'L'), ground);
    case 'E3'
        add_block([sources 'AC Voltage Source'], [model '/S'], 'amp', '3', 'shift', '30', 'frequency', '1e3');
        add_block([elements 'Resistor'], [model '/R'], 'R', '50');
        add_block([elements 'Inductor'], [model '/L'], 'l', '10e-3', 'r', '0', 'g', '0', ...
            'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0');
        add_block([elements 'Capacitor'], [model '/C'], 'c', '1e-6', 'r', '0', 'g', '0', ...
            'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
        series_chain(model, {'S', 'R', 'L', 'A', 'C'}, ground);
        connect_plus_minus(model, 'Vm', plus_of(model, 'C'), ground);
    case {'E4', 'E5', 'E7'}
        if strcmp(name, 'E4')
            add_block([sources 'DC Current Source'], [model '/S'], 'i0', '3e-3');
            capacitance = '2e-6';
            resistance = '500';
        elseif strcmp(name, 'E5')
            add_block([sources 'AC Current Source'], [model '/S'], 'amp', '2e-3', 'shift', '-45', 'frequency', '500');
            capacitance = '1e-6';
            resistance = '1e3';
        else
            add_ramp_source(model, 2, 'current');
            capacitance = '2e-6';
            resistance = '500';
        end
        add_block([elements 'Capacitor'], [model '/C'], 'c', capacitance, 'r', '0', 'g', '0', ...
            'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
        add_block([elements 'Resistor'], [model '/R'], 'R', resistance);
        node = plus_of(model, 'S');
        add_line(model, minus_of(model, 'S'), ground, 'autorouting', 'on');
        add_line(model, plus_of(model, 'C'), node, 'autorouting', 'on');
        add_line(model, minus_of(model, 'C'), ground, 'autorouting', 'on');
        add_line(model, plus_of(model, 'A'), node, 'autorouting', 'on');
        add_line(model, minus_of(model, 'A'), plus_of(model, 'R'), 'autorouting', 'on');
        add_line(model, minus_of(model, 'R'), ground, 'autorouting', 'on');
        connect_plus_minus(model, 'Vm', node, ground);
    case 'E6'
        add_ramp_source(model, 1000, 'voltage');
        add_block([elements 'Resistor'], [model '/R'], 'R', '1e3');
        add_block([elements 'Capacitor'], [model '/C'], 'c', '1e-6', 'r', '0', 'g', '0', ...
            'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
        series_chain(model, {'S', 'R', 'A', 'C'}, ground);
        connect_plus_minus(model, 'Vm', plus_of(model, 'C'), ground);
end
end

% 소자를 차례로 직렬 연결한다: 첫 소자의 +가 둘째의 +에, ..., 첫 소자의 -와 마지막 소자의 -는 접지.
% 첫 소자(원천)는 + 포트에서 전류를 내보낸다.
function series_chain(model, names, ground)
add_line(model, minus_of(model, names{1}), ground, 'autorouting', 'on');
previous = plus_of(model, names{1});
for k = 2:numel(names)
    add_line(model, previous, plus_of(model, names{k}), 'autorouting', 'on');
    previous = minus_of(model, names{k});
end
add_line(model, previous, ground, 'autorouting', 'on');
end
