function model = simscape_electrical_variable(output_folder, name)
% 작업 055b: 전기 블록 5개 (Switch, Variable Resistor, Memristor, Mutual Inductor, Thermal Resistor)의
% 시험 회로 C1~C5를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_electrical_variable()                 -> benchmarks/data/simscape_electrical_variable_C1.csv ... C5.csv
%       simscape_electrical_variable(output_folder)    -> 그 폴더에 같은 이름으로
%       model = simscape_electrical_variable([], name) -> 모델 name (예: 'C1')만 만들고 이름을 돌려준다 (속도 측정용)
% 회로는 docs/tasks/055b-electrical-variable.md의 표, benchmarks/electrical_variable_fixtures.jl과 같다.
% 출력은 Nuri 회로망 블록의 출력 순서와 같다 (센서를 더한 순서).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep = t_end/50. 기록 시각 101개 (0..t_end 등간격).
% 포트 (R2026a에서 확인): 두 단자 소자와 센서 LConn(1) = +, RConn(1) = − (센서는 RConn(1) = 신호, RConn(2) = −).
% Switch: LConn = [+], RConn = [vT, −]. Variable Resistor: LConn = [R, +], RConn = [−].
% Mutual Inductor: LConn = [1+, 1−], RConn = [2+, 2−]. Thermal Resistor: LConn = [H, +], RConn = [−].
% Temperature Sensor: LConn = [A], RConn = [B, 신호]. 제어 신호는 PS Sine Wave (RConn(1))다.

names = {'C1', 'C2', 'C3', 'C4', 'C5'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_electrical_variable_' names{k} '.csv']), 'w');
    header = ['t_s', sprintf(',y%d', 1:size(out.yout, 2))];
    fprintf(file_id, '%s\n', header);
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_circuit(name)
model = ['electrical_variable_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
H = 'fl_lib/Thermal/Thermal Elements/';
P = 'fl_lib/Physical Signals/Sources/';
cap = @(c) {'c', c, 'r', '0', 'g', '0', 'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0'};
dc = @(v) {'v0', v};
res = @(r) {'R', r};
sine = @(amplitude, bias, f) {'amplitude', amplitude, 'bias', bias, 'frequency_SI', f, 'frequency_SI_unit', 'Hz', 'phase', '0'};
ammeter = [M 'Current Sensor'];
voltmeter = [M 'Voltage Sensor'];
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 포트 L1 = LConn(1), R2 = RConn(2). 절점 'y3'은 출력 3번 (PS-Simulink 변환기와 Outport를 만든다).
switch name
    case 'C1'
        stop_s = 40e-3;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('10'), {'L1', 's', 'R1', 'ground'}}
            {'R', [E 'Resistor'], res('100'), {'L1', 's', 'R1', 'a'}}
            {'I', ammeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y1'}}
            {'SW', [E 'Switch'], {'R_closed', '0.01', 'G_open', '1e-8', 'Threshold', '0.5'}, {'L1', 'b', 'R1', 'ctrl', 'R2', 'c'}}
            {'C', [E 'Capacitor'], cap('10e-6'), {'L1', 'c', 'R1', 'ground'}}
            {'RL', [E 'Resistor'], res('1e3'), {'L1', 'c', 'R1', 'ground'}}
            {'V', voltmeter, {}, {'L1', 'c', 'R2', 'ground', 'R1', 'y2'}}
            {'U', [P 'PS Sine Wave'], sine('1', '0', '50'), {'R1', 'ctrl'}}
            };
    case 'C2'
        stop_s = 20e-3;
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
            {'I', ammeter, {}, {'L1', 's', 'R2', 'a', 'R1', 'y1'}}
            {'RV', [E 'Variable Resistor'], {'Rmin', '10'}, {'L1', 'ctrl', 'L2', 'a', 'R1', 'c'}}
            {'C', [E 'Capacitor'], cap('10e-6'), {'L1', 'c', 'R1', 'ground'}}
            {'V', voltmeter, {}, {'L1', 'c', 'R2', 'ground', 'R1', 'y2'}}
            {'U', [P 'PS Sine Wave'], sine('100', '50', '100'), {'R1', 'ctrl'}}
            };
    case 'C3'
        stop_s = 2;
        blocks = {
            {'Is', [S 'AC Current Source'], {'amp', '0.01', 'shift', '0', 'frequency', '1'}, {'L1', 'a', 'R1', 'ground'}}
            {'M', [E 'Memristor'], {'Ra', '1', 'Rb', '100', 'Q0', '1e-2', 'x0', '0.5', 'pwindow', '2'}, {'L1', 'a', 'R1', 'ground'}}
            {'V', voltmeter, {}, {'L1', 'a', 'R2', 'ground', 'R1', 'y1'}}
            };
    case 'C4'
        stop_s = 5e-3;
        mi = {'L1', '10e-3', 'L2', '4e-3', 'k', '0.9', 'i1_specify', 'on', 'i1_priority', 'High', 'i1', '0', ...
            'i2_specify', 'on', 'i2_priority', 'High', 'i2', '0'};
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
            {'R1', [E 'Resistor'], res('10'), {'L1', 's', 'R1', 'a'}}
            {'I1', ammeter, {}, {'L1', 'a', 'R2', 'b', 'R1', 'y1'}}
            {'MI', [E 'Mutual Inductor'], mi, {'L1', 'b', 'L2', 'ground', 'R1', 'c', 'R2', 'ground'}}
            {'I2', ammeter, {}, {'L1', 'd', 'R2', 'c', 'R1', 'y2'}}
            {'R2', [E 'Resistor'], res('5'), {'L1', 'd', 'R1', 'ground'}}
            };
    case 'C5'
        stop_s = 10;
        tr = {'R0', '10', 'T0', '298.15', 'alpha', '4e-3', 'tc', '10', 'K_d', '1e-3', ...
            'T_specify', 'on', 'T_priority', 'High', 'T', '300'};
        blocks = {
            {'Vs', [S 'DC Voltage Source'], dc('1'), {'L1', 's', 'R1', 'ground'}}
            {'I', ammeter, {}, {'L1', 's', 'R2', 'a', 'R1', 'y1'}}
            {'RT', [E 'Thermal Resistor'], tr, {'L1', 'h', 'L2', 'a', 'R1', 'ground'}}
            {'INS', [H 'Perfect Insulator'], {}, {'L1', 'h'}}
            {'T', 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor', {}, {'L1', 'h', 'R1', 'hground', 'R2', 'y2'}}
            };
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
% 기준 절점 블록을 붙인다.
references = {'ground', [E 'Electrical Reference']; 'hground', [H 'Thermal Reference']};
for r = 1:size(references, 1)
    if isKey(nodes, references{r, 1})
        path = [model '/' references{r, 1}];
        add_block(references{r, 2}, path);
        h = get_param(path, 'PortHandles');
        add_line(model, h.LConn(1), nodes(references{r, 1}), 'autorouting', 'on');
    end
end
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('ground'), 'autorouting', 'on');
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
