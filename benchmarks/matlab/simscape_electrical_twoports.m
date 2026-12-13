function model = simscape_electrical_twoports(output_folder, name)
% 작업 055a: 전기 블록 12개 (Floating Reference, Gyrator, Ideal Transformer, Infinite Resistance, Open Circuit, Op-Amp,
% 회전·직선 전기기계 변환기, 제어 원천 네 개)의 시험 회로 A1~A11을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_electrical_twoports()                 -> benchmarks/data/simscape_electrical_twoports_A1.csv ... A11.csv
%       simscape_electrical_twoports(output_folder)    -> 그 폴더에 같은 이름으로
%       model = simscape_electrical_twoports([], name) -> 모델 name (예: 'A4')만 만들고 이름을 돌려준다 (속도 측정용)
% 회로는 docs/tasks/055a-electrical-twoports.md의 표, benchmarks/electrical_twoports_fixtures.jl과 같다.
% 출력은 Nuri 회로망 블록의 출력 순서와 같다 (센서를 더한 순서, 모션 센서는 속도, 위치).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep = t_end/50. 기록 시각 101개 (0..t_end 등간격).
% 포트 (R2026a에서 확인): 두 단자 소자와 센서 LConn(1) = +, RConn(1) = − (센서는 RConn(1) = 신호, RConn(2) = −).
% Gyrator, Ideal Transformer: LConn = [1+, 1−], RConn = [2+, 2−]. Op-Amp: LConn = [+, −], RConn = [out].
% 변환기와 제어 원천 (위·아래 포트): LConn = [+ 또는 p1, R 또는 p2/head], RConn = [− 또는 n1, C 또는 n2/tail].
% 모션 센서: LConn(1) = R, RConn = [C, 속도, 위치].

names = {'A1', 'A2', 'A3', 'A4', 'A5', 'A6', 'A7', 'A8', 'A9', 'A10', 'A11'};
if nargin >= 2
    model = build_circuit(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    model = build_circuit(names{k});
    stop_s = str2double(get_param(model, 'StopTime'));
    set_param(model, 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', num2str(stop_s / 50, 17));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_electrical_twoports_' names{k} '.csv']), 'w');
    header = ['t_s', sprintf(',y%d', 1:size(out.yout, 2))];
    fprintf(file_id, '%s\n', header);
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_circuit(name)
model = ['electrical_twoports_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
R = 'fl_lib/Mechanical/Rotational Elements/';
T = 'fl_lib/Mechanical/Translational Elements/';
X = 'fl_lib/Mechanical/Mechanical Sensors/';
cap = @(c) {'c', c, 'r', '0', 'g', '0', 'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0'};
dc = @(v) {'v0', v};
res = @(r) {'R', r};
ammeter = [M 'Current Sensor'];
voltmeter = [M 'Voltage Sensor'];
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 포트 L1 = LConn(1), R2 = RConn(2). 절점 'y3'은 출력 3번 (PS-Simulink 변환기와 Outport를 만든다).
input_rc = {
    {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
    {'R', [E 'Resistor'], res('1e3'), {'L1', 's', 'R1', 'a'}}
    {'C', [E 'Capacitor'], cap('1e-6'), {'L1', 'a', 'R1', 'ground'}}
    };
switch name
    case 'A1'
        stop_s = 30e-3;
        blocks = {
            {'Vin', [S 'DC Voltage Source'], dc('1'), {'L1', 'in', 'R1', 'ground'}}
            {'R1', [E 'Resistor'], res('1e3'), {'L1', 'in', 'R1', 'm'}}
            {'U', [E 'Op-Amp'], {}, {'L1', 'ground', 'L2', 'm', 'R1', 'o'}}
            {'Rf', [E 'Resistor'], res('10e3'), {'L1', 'm', 'R1', 'o'}}
            {'C', [E 'Capacitor'], cap('1e-6'), {'L1', 'm', 'R1', 'o'}}
            {'Vo', voltmeter, {}, {'L1', 'o', 'R2', 'ground', 'R1', 'y1'}}
            {'IL', ammeter, {}, {'L1', 'o', 'R2', 'l', 'R1', 'y2'}}
            {'RL', [E 'Resistor'], res('2e3'), {'L1', 'l', 'R1', 'ground'}}
            };
    case 'A2'
        stop_s = 5e-4;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
            {'R', [E 'Resistor'], res('100'), {'L1', 's', 'R1', 'a'}}
            {'I1', ammeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y1'}}
            {'Gy', [E 'Gyrator'], {'G', '0.01'}, {'L1', 'b', 'L2', 'ground', 'R1', 'c', 'R2', 'ground'}}
            {'C', [E 'Capacitor'], cap('1e-6'), {'L1', 'c', 'R1', 'ground'}}
            {'V2', voltmeter, {}, {'L1', 'c', 'R2', 'ground', 'R1', 'y2'}}
            };
    case 'A3'
        stop_s = 7e-3;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('10'), {'L1', 's', 'R1', 'ground'}}
            {'R1', [E 'Resistor'], res('10'), {'L1', 's', 'R1', 'a'}}
            {'I1', ammeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y1'}}
            {'Tr', [E 'Ideal Transformer'], {'n', '2'}, {'L1', 'b', 'L2', 'ground', 'R1', 'c', 'R2', 'ground'}}
            {'I2', ammeter, {}, {'L1', 'c', 'R2', 'd', 'R1', 'y2'}}
            {'R2', [E 'Resistor'], res('100'), {'L1', 'd', 'R1', 'e'}}
            {'C', [E 'Capacitor'], cap('10e-6'), {'L1', 'e', 'R1', 'ground'}}
            {'VC', voltmeter, {}, {'L1', 'e', 'R2', 'ground', 'R1', 'y3'}}
            };
    case 'A4'
        stop_s = 0.5;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('12'), {'L1', 's', 'R1', 'ground'}}
            {'R', [E 'Resistor'], res('2'), {'L1', 's', 'R1', 'a'}}
            {'L', [E 'Inductor'], {'l', '0.01', 'r', '0', 'g', '0', 'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0'}, {'L1', 'a', 'R1', 'b'}}
            {'I', ammeter, {}, {'L1', 'b', 'R2', 'c', 'R1', 'y1'}}
            {'M', [E 'Rotational Electromechanical Converter'], {'K', '0.05'}, {'L1', 'c', 'RConn1', 'ground', 'L2', 'w', 'R2', 'rground'}}
            {'J', [R 'Inertia'], {'inertia', '1e-3', 'w_specify', 'on', 'w_priority', 'High', 'w', '0'}, {'L1', 'w'}}
            {'B', [R 'Rotational Damper'], {'D', '1e-4'}, {'L1', 'w', 'R1', 'rground'}}
            {'Sen', sprintf('%sIdeal Rotational\nMotion Sensor', X), {}, {'L1', 'w', 'R1', 'rground', 'R2', 'y2', 'R3', 'y3'}}
            };
    case 'A5'
        stop_s = 0.5;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('5'), {'L1', 's', 'R1', 'ground'}}
            {'R', [E 'Resistor'], res('4'), {'L1', 's', 'R1', 'a'}}
            {'I', ammeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y1'}}
            {'M', [E 'Translational Electromechanical Converter'], {'K', '2'}, {'L1', 'b', 'RConn1', 'ground', 'L2', 'x', 'R2', 'tground'}}
            {'m', [T 'Mass'], {'mass', '0.05', 'v_specify', 'on', 'v_priority', 'High', 'v', '0'}, {'L1', 'x'}}
            {'k', [T 'Translational Spring'], {'spr_rate', '400', 'x_specify', 'on', 'x_priority', 'High', 'x', '0'}, {'L1', 'x', 'R1', 'tground'}}
            {'c', [T 'Translational Damper'], {'D', '0.5'}, {'L1', 'x', 'R1', 'tground'}}
            {'Sen', sprintf('%sIdeal Translational\nMotion Sensor', X), {}, {'L1', 'x', 'R1', 'tground', 'R2', 'y2', 'R3', 'y3'}}
            };
    case 'A6'
        stop_s = 5e-3;
        blocks = [input_rc; {
            {'Ev', [S 'Voltage-Controlled Voltage Source'], {'K', '5'}, {'L1', 'a', 'R1', 'ground', 'L2', 'o', 'R2', 'ground'}}
            {'I', ammeter, {}, {'L1', 'o', 'R2', 'l', 'R1', 'y1'}}
            {'RL', [E 'Resistor'], res('500'), {'L1', 'l', 'R1', 'ground'}}
            }];
    case 'A7'
        stop_s = 5e-3;
        blocks = [input_rc; {
            {'G', [S 'Voltage-Controlled Current Source'], {'K', '1e-3'}, {'L1', 'a', 'R1', 'ground', 'L2', 'o', 'R2', 'ground'}}
            {'I', ammeter, {}, {'L1', 'o', 'R2', 'l', 'R1', 'y1'}}
            {'C2', [E 'Capacitor'], cap('2e-6'), {'L1', 'l', 'R1', 'ground'}}
            {'V', voltmeter, {}, {'L1', 'l', 'R2', 'ground', 'R1', 'y2'}}
            }];
    case {'A8', 'A9'}
        stop_s = 5e-3;
        if strcmp(name, 'A8')
            source = {'H', [S 'Current-Controlled Voltage Source'], {'K', '100'}, {'L1', 'a', 'R1', 'b', 'L2', 'o', 'R2', 'ground'}};
        else
            source = {'F', [S 'Current-Controlled Current Source'], {'K', '3'}, {'L1', 'a', 'R1', 'b', 'L2', 'o', 'R2', 'ground'}};
        end
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
            {'R', [E 'Resistor'], res('1e3'), {'L1', 's', 'R1', 'a'}}
            source
            {'C', [E 'Capacitor'], cap('1e-6'), {'L1', 'b', 'R1', 'ground'}}
            {'RL', [E 'Resistor'], res('500'), {'L1', 'o', 'R1', 'ground'}}
            {'V', voltmeter, {}, {'L1', 'o', 'R2', 'ground', 'R1', 'y1'}}
            };
    case 'A10'
        stop_s = 2.5e-3;
        fr = {'C', '1e-6', 'C_unit', 'F', 'G_parasitic', '1e-3', 'v_specify', 'on', 'v_priority', 'High', 'v', '0'};
        blocks = {
            {'Is', [S 'DC Current Source'], {'i0', '1e-3'}, {'L1', 'a', 'R1', 'b'}}
            {'FA', [E 'Floating Reference'], fr, {'L1', 'a'}}
            {'FB', [E 'Floating Reference'], fr, {'L1', 'b'}}
            {'IR', ammeter, {}, {'L1', 'a', 'R2', 'r', 'R1', 'y1'}}
            {'R', [E 'Resistor'], res('2e3'), {'L1', 'r', 'R1', 'b'}}
            {'V', voltmeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y2'}}
            };
    case 'A11'
        stop_s = 5e-3;
        blocks = [input_rc; {
            {'Rinf', [E 'Infinite Resistance'], {}, {'L1', 's', 'R1', 'a'}}
            {'Open', [E 'Open Circuit'], {}, {'L1', 'a'}}
            {'V', voltmeter, {}, {'L1', 'a', 'R2', 'ground', 'R1', 'y1'}}
            }];
end

add_block('nesl_utility/Solver Configuration', [model '/Solver']);
nodes = containers.Map();
for b = 1:numel(blocks)
    spec = blocks{b};
    path = [model '/' spec{1}];
    add_block(spec{2}, path, 'Position', [100 + 120 * b, 100, 160 + 120 * b, 140]);
    params = spec{3};
    for p = 1:2:numel(params)
        set_param(path, params{p}, params{p + 1});
    end
    handles = get_param(path, 'PortHandles');
    ports = spec{4};
    for p = 1:2:numel(ports)
        port = ports{p};
        if startsWith(port, 'RConn')
            handle = handles.RConn(str2double(port(6:end)));
        elseif port(1) == 'L'
            handle = handles.LConn(str2double(port(2:end)));
        else
            handle = handles.RConn(str2double(port(2:end)));
        end
        node = ports{p + 1};
        if node(1) == 'y'
            add_output(model, handle, str2double(node(2:end)));
        elseif isKey(nodes, node)
            add_line(model, nodes(node), handle, 'autorouting', 'on');
        else
            nodes(node) = handle;
        end
    end
end
% 기준 절점 블록을 붙인다. A10에는 전기 기준이 없다 (Floating Reference만).
references = {'ground', [E 'Electrical Reference']; 'rground', [R 'Mechanical Rotational Reference']; ...
    'tground', [T 'Mechanical Translational Reference']};
for r = 1:size(references, 1)
    if isKey(nodes, references{r, 1})
        path = [model '/' references{r, 1}];
        add_block(references{r, 2}, path);
        h = get_param(path, 'PortHandles');
        add_line(model, h.LConn(1), nodes(references{r, 1}), 'autorouting', 'on');
    end
end
solver = get_param([model '/Solver'], 'PortHandles');
first = nodes.keys();
add_line(model, solver.RConn(1), nodes(first{1}), 'autorouting', 'on');
set_param(model, 'StopTime', num2str(stop_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s), ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function add_output(model, handle, index)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
