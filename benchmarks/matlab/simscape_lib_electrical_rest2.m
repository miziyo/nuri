function result = simscape_lib_electrical_rest2(output_folder, selected, tolerance_factor)
% 작업 173 (정확도 감사 4차 ②): 아크 차단기, 스위치 선택, 연결자, 구동기, 집적 회로, 논리 시험 모델을 Simscape Electrical로 푼다.
% 사용법, 파일 이름, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   Circuit Breaker (with arc): L = [vT, 1], R = [2]. Semiconductor Switch Selector: L = [게이트], R = [위 단자, 아래 단자].
%   Busbar: L = [~1, ~3], R = [~2]. Busbar (DC): L = [1+, 1−, 3+, 3−], R = [2+, 2−]. Cable and Connectors: L = [In 묶음], R = [Out 묶음].
%   Gate Driver: L = [u], R = [G, S]. Half-Bridge Driver (전기 입력): L = [PWM, REF], R = [HO, HS, LO, LS].
%   Current Limiter: L = [+, (Lim)], R = [−] (열 포트 있으면 R = [−, H]). Optocoupler: L = [애노드, C], R = [캐소드, E].
%   연산 증폭기, Comparator: L = [+, −], R = [out]. Multiplier: L = [X1, X2, Y1, Y2, Z1, Z2], R = [out]. OTA: L = [+, −], R = [C, out].
%   VCO: L = [1+, 2+], R = [1−, 2−]. Controlled PWM: L = [ref+, ref−] 또는 [u], R = [PWM, REF]. Push-Pull: L = [X], R = [J].
%   논리 게이트: L = [입력...], R = [출력...] (플립플롭: L = [D, Clk], R = [Q, !Q]).

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'arc_breaker_A1', 'arc_breaker_A2', 'switch_selector_S1', 'switch_selector_S2', 'switch_selector_S3', ...
    'switch_selector_S4', 'switch_selector_S5', 'switch_selector_S6', 'connectors_B1', 'connectors_D1', 'connectors_C1', ...
    'drivers_limiters_B1', 'drivers_limiters_B2', 'drivers_limiters_B3', 'drivers_limiters_B4', ...
    'integrated_circuits_A1', 'integrated_circuits_A2', 'integrated_circuits_A3', 'integrated_circuits_A4', ...
    'logic_gates_L1', 'logic_gates_L2', 'logic_gates_L3', 'logic_gates_L4', 'logic_gates_L5', 'logic_gates_L6', ...
    'logic_gates_L7', 'logic_gates_L8', 'sequential_logic_S1', 'sequential_logic_S2', 'sequential_logic_S3', ...
    'sequential_logic_S4', 'push_pull_output_U1', 'push_pull_output_U2', 'signal_ics_O1', 'signal_ics_O2', ...
    'signal_ics_V1', 'signal_ics_V2', 'signal_ics_V3', 'signal_ics_P1', 'signal_ics_P2', 'signal_ics_P3'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(key) build_case(T, key);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, key)
separator = find(key == '_', 1, 'last');
group = key(1:separator - 1);
name = key(separator + 1:end);
switch group
    case 'arc_breaker'
        blocks = arc_blocks(T, name);
        times = [0.02, 2000];
    case 'switch_selector'
        blocks = selector_blocks(T, name);
        times = [1e-3, 20];
    case 'connectors'
        blocks = connector_blocks(T, name);
        times = struct('B1', [0.04, 40], 'D1', [0.02, 40], 'C1', [5e-3, 40]).(name);
    case 'drivers_limiters'
        blocks = driver_blocks(T, name);
        times = struct('B1', [3e-3, 600], 'B2', [3e-3, 600], 'B3', [0.1, 200], 'B4', [0.04, 400]).(name);
    case 'integrated_circuits'
        blocks = circuit_blocks(T, name);
        times = struct('A1', [0.04, 400], 'A2', [3e-3, 300], 'A3', [0.1, 500], 'A4', [0.04, 400]).(name);
    case 'logic_gates'
        blocks = gate_blocks(T, name);
        times = [1.6e-3, 400];
    case 'sequential_logic'
        blocks = sequential_blocks(T, name);
        times = [1.6e-3, 400];
    case 'push_pull_output'
        blocks = push_pull_blocks(T, name);
        times = [6e-4, 300];
    case 'signal_ics'
        blocks = signal_blocks(T, name);
        times = [1.6e-3, 400];
        if name(1) == 'P'
            times(1) = 1.63e-3;
        end
end
case_data = struct('blocks', {blocks}, 'stop_s', times(1), 'steps', times(2));
if strcmp(key, 'switch_selector_S6')
    case_data.prepare = @copy_mosfet_defaults;
elseif strcmp(group, 'push_pull_output')
    % 보호 다이오드 사건에서 RelTol 1e-10은 걸음이 반올림 한계까지 줄어 끝나지 않는다.
    case_data.options = {'RelTol', '1e-8', 'AbsTol', '1e-10'};
end
end

function blocks = arc_blocks(T, name)
if strcmp(name, 'A1')
    amplitude = 2e3;
    parameters = {'tau', '1e-5', 'P', '30900', 'g0', '1e4'};
    open_s = 0.004;
else
    amplitude = 1e3;
    parameters = {'tau', '5e-5', 'P', '2e4', 'g0', '1e3'};
    open_s = 0.002;
end
blocks = {T.sine_signal('Signal', 'u', amplitude, 0, 50, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Resistor', 's', 'r', 1)
    T.inductor('Inductor', 'r', 'l', 0.01, 0); T.current_sensor('Current', 'l', 'm', 'y1')
    T.step_signal('Control', 'v', open_s, 0, 1)
    {'Breaker', 'ee_lib/Switches & Breakers/Circuit Breaker~(with arc)', parameters, {'L1', 'v', 'L2', 'm', 'R1', 'ground'}}
    T.capacitor('Capacitor', 'm', 'ground', 1e-6, 0); T.voltage_sensor('Voltage', 'm', 'y2')};
end

function blocks = selector_blocks(T, name)
choices = struct('S1', {{'IGBT', 'Ideal Semiconductor Switch'}}, 'S2', {{'MOSFET', 'MOSFET (Ideal, Switching)'}}, ...
    'S3', {{'IGBT', 'IGBT (Ideal, Switching)'}}, 'S4', {{'Thyristor', 'Thyristor (Piecewise Linear)'}}, ...
    'S5', {{'GTO', 'GTO'}}, 'S6', {{'MOSFET', 'N-Channel MOSFET'}});
choice = choices.(name);
selector = {'Device', 'ee_lib/Semiconductors &~Converters/Semiconductor Switch Selector', ...
    {'SwitchType', choice{1}, 'LibraryBlockName', choice{2}}, {'L1', 'g', 'R1', 'd', 'R2', 'ground'}};
if strcmp(name, 'S6')
    drive = {T.sine_signal('Signal', 'u', 12, 0, 500, 0); T.voltage_source('Source', 'u', 's')
        T.sine_signal('GateSignal', 'w', 10, 0, 1e3, 0); T.voltage_source('Gate', 'w', 'e'); T.resistor('GateResistor', 'e', 'g', 10)};
else
    drive = {T.dc_voltage('Source', 's', 12); T.step_signal('Gate', 'g', 0.525e-3, 0, 10)};
end
blocks = [drive; {T.current_sensor('Current', 's', 'm', 'y1'); T.resistor('Load', 'm', 'd', 10); selector}];
end

% 선택 블록은 앞서 고른 소자와 값을 나누어 써서 N-Channel MOSFET의 R_DS(on)과 V_th가 라이브러리 기본값과 다르다 (0.001 Ω, 0.5 V).
% R_DS(on)이 R_S + R_D보다 작아 컴파일되지 않으므로 라이브러리 블록의 기본값을 옮긴다.
function copy_mosfet_defaults(model)
library = ['ee_lib/Semiconductors &' newline 'Converters/N-Channel MOSFET'];
device = [model '/Device/Switch'];
names = fieldnames(get_param(library, 'DialogParameters'));
for k = 1:numel(names)
    if ~strcmp(get_param(device, names{k}), get_param(library, names{k}))
        set_param(device, names{k}, get_param(library, names{k}));
    end
end
end

function blocks = connector_blocks(T, name)
C = 'ee_lib/Connectors &~References/';
three = {'n_nodes', 'ee.enum.connectors.busbar_number_of_connections.three'};
split = @(label, bundle, nodes) {label, [C 'Phase Splitter'], {}, {'L1', bundle, 'R1', nodes{1}, 'R2', nodes{2}, 'R3', nodes{3}}};
switch name
    case 'B1'
        blocks = {{'Source', 'ee_lib/Sources/Voltage~Source~(Three-Phase)', {'vline_rms', '400', 'freq', '50', ...
                'impedance_option', '4', 'R', '0.2', 'L', '2e-3', ...
                'I_specify', 'on', 'I_priority', 'High', 'I', '[0, 0, 0]'}, {'L1', 'ground', 'R1', 'n1'}}
            {'Busbar', [C 'Busbar'], three, {'L1', 'n1', 'L2', 'n3', 'R1', 'n2'}}
            split('Split1', 'n1', {'a1', 'b1', 'c1'}); split('Split2', 'n2', {'a2', 'b2', 'c2'}); split('Split3', 'n3', {'a3', 'b3', 'c3'})
            T.current_sensor('Current2a', 'a2', 'la', 'y1'); T.current_sensor('Current3b', 'b3', 'kb', 'y2')
            T.voltage_sensor('Voltage', 'a1', 'y3')};
        starts = {'la', 'b2', 'c2'; 'a3', 'kb', 'c3'};
        for k = 1:3
            blocks = [blocks; {T.resistor(sprintf('LoadR%d', k), starts{1, k}, sprintf('m%d', k), 20)
                T.inductor(sprintf('LoadL%d', k), sprintf('m%d', k), 'ground', 50e-3, 0)
                T.resistor(sprintf('Load%d', k), starts{2, k}, 'ground', 30)}]; %#ok<AGROW>
        end
    case 'D1'
        capacitor = T.capacitor('Capacitor', 'c2', 'n2', 1e-3, 0);
        blocks = {T.dc_voltage('Source', 's', 24); T.resistor('SourceR', 's', 'p1', 0.1)
            {'Busbar', [C 'Busbar (DC)'], three, {'L1', 'p1', 'L2', 'ground', 'L3', 'p3', 'L4', 'n3', 'R1', 'p2', 'R2', 'n2'}}
            T.current_sensor('Current2', 'p2', 'q2', 'y1'); T.resistor('CapacitorR', 'q2', 'c2', 0.5); capacitor
            T.current_sensor('Current3', 'p3', 'q3', 'y2'); T.resistor('Load', 'q3', 'n3', 10)
            T.voltage_between('Voltage', 'p3', 'n3', 'y3')};
    case 'C1'
        cable = {'multiConductors', 'true', 'nConductors', '3', 'L', '20', 'gaugeChoice', 'ee.enum.connectors.gaugeConductor.AWG10', ...
            'modelCableInductance', 'true', 'interPinConductance', '1e-3'};
        array = {'numInputConnections', 'ee.enum.connectors.numArrayOfNodesConnections.three'};
        blocks = {T.sine_signal('Signal', 'u', 10, 0, 1000, 0); T.voltage_source('Source', 'u', 's')
            T.current_sensor('Current', 's', 'i1', 'y1')
            {'Inputs', [C 'Array of Electrical~Nodes'], array, {'L1', 'i1', 'L2', 'ground', 'L3', 'i3', 'R1', 'in'}}
            {'Cable', [C 'Cable and Connectors'], cable, {'L1', 'in', 'R1', 'out'}}
            {'Outputs', [C 'Array of Electrical~Nodes'], array, {'L1', 'o1', 'L2', 'o2', 'L3', 'o3', 'R1', 'out'}}
            {'Open', [C 'Open Circuit'], {}, {'L1', 'i3'}}; {'Open2', [C 'Open Circuit'], {}, {'L1', 'o3'}}
            T.resistor('Load1', 'o1', 'ground', 2); T.resistor('Load2', 'o2', 'ground', 3); T.voltage_sensor('Voltage', 'o2', 'y2')};
end
end

function blocks = driver_blocks(T, name)
S = 'ee_lib/Semiconductors &~Converters/';
seconds = @(pairs) reshape([cellfun(@(p) [p '_unit'], pairs(1:2:end), 'UniformOutput', false); ...
    repmat({'s'}, 1, numel(pairs) / 2); pairs(1:2:end); pairs(2:2:end)], 1, []);
switch name
    case 'B1'
        parameters = [seconds({'tHigh', '50e-6', 'tLow', '30e-6'}), {'rHigh', '10', 'rLow', '5'}];
        blocks = {T.sine_signal('Signal', 'u', 1, 0, 1000, 0)
            {'Driver', [S 'Gate Driver'], parameters, {'L1', 'u', 'R1', 'g', 'R2', 'ground'}}
            T.capacitor('Gate', 'g', 'ground', 1e-6, 0); T.voltage_sensor('Voltage', 'g', 'y1')};
    case 'B2'
        parameters = [{'port_option', 'ee.enum.controlport.elec'}, seconds({'tpLH', '20e-6', 'tdLH', '60e-6', 'tpHL', '20e-6', ...
            'tdHL', '60e-6'}), {'rHigh', '2', 'rLow', '2'}];
        blocks = {T.sine_signal('Signal', 'u', 2.5, 2.5, 1000, 0); T.voltage_source('Pwm', 'u', 'pwm')
            {'Driver', [S 'Half-Bridge Driver'], parameters, {'L1', 'pwm', 'L2', 'ground', 'R1', 'ho', 'R2', 'ground', 'R3', 'lo', ...
                'R4', 'ground'}}
            T.capacitor('HighGate', 'ho', 'ground', 1e-6, 0); T.capacitor('LowGate', 'lo', 'ground', 1e-6, 0)
            T.voltage_sensor('HighVoltage', 'ho', 'y1'); T.voltage_sensor('LowVoltage', 'lo', 'y2')};
    case 'B3'
        E = 'ee.enum.semiconductors.currLimType.';
        H = 'fl_lib/Thermal/';
        limiter = @(label, parameters, ports) {label, [S 'Current Limiter'], parameters, ports};
        blocks = {T.sine_signal('Signal', 'u', 1, 0, 50, 0); T.voltage_source('Source', 'u', 's')
            T.sine_signal('Limit', 'lim', 0.3, 0.5, 20, 0)
            T.current_sensor('Sensor1', 's', 'n1', 'y1'); limiter('Limiter1', {}, {'L1', 'n1', 'R1', 'ground'})
            T.current_sensor('Sensor2', 's', 'n2', 'y2')
            limiter('Limiter2', {'limType', [E 'asymLim'], 'iLimReverse', '0.5'}, {'L1', 'n2', 'R1', 'ground'})
            T.current_sensor('Sensor3', 's', 'n3', 'y3')
            limiter('Limiter3', {'limType', [E 'varLim']}, {'L1', 'n3', 'L2', 'lim', 'R1', 'ground'})
            T.current_sensor('Sensor4', 's', 'n4', 'y4')
            limiter('Limiter4', [{'SourceFile', 'ee.semiconductors.current_limiter_thermal', 'thermal_mass', '0.01'}, ...
                T.high_target('temperature', 298.15)], {'L1', 'n4', 'R1', 'ground', 'R2', 'h'})
            {'Loss', [H 'Thermal Elements/Thermal Resistance'], {'resistance', '1'}, {'L1', 'h', 'R1', 'air'}}
            {'Ambient', [H 'Thermal Sources/Temperature Source'], {'temperature', '298.15'}, {'L1', 'air'}}
            {'ThermalReference', [H 'Thermal Elements/Thermal Reference'], {}, {'L1', 'tground'}}
            {'Temperature', [H 'Thermal Sensors/Temperature Sensor'], {}, {'L1', 'h', 'R1', 'tground', 'R2', 'y5'}}};
    case 'B4'
        blocks = {T.sine_signal('Signal', 'u', 3, 0, 50, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'a', 100)
            {'Coupler', [S 'Optocoupler'], {'CJ', '0'}, {'L1', 'a', 'L2', 'c', 'R1', 'ground', 'R2', 'ground'}}
            T.dc_voltage('Supply', 'v', 5); T.resistor('Collector', 'v', 'c', 1e3); T.voltage_sensor('Voltage', 'c', 'y1')};
end
end

function blocks = circuit_blocks(T, name)
I = 'ee_lib/Integrated Circuits/';
switch name
    case 'A1'
        device = {T.sine_signal('Signal', 'u', 2, 0, 50, 0); T.voltage_source('Source', 'u', 's')
            T.resistor('R1', 's', 'm', 1e3); T.resistor('R2', 'm', 'out', 1e4)
            {'Amplifier', [I 'Finite-Gain Op-Amp'], {}, {'L1', 'ground', 'L2', 'm', 'R1', 'out'}}};
    case 'A2'
        parameters = {'A', '10', 'f', '1e3', 'Vdotmax', '5000', 'Vmin', '-8', 'Vmax', '8', 'Rout', '100'};
        device = {T.sine_signal('Signal', 'u', 1, 0, 1000, 0); T.voltage_source('Source', 'u', 's')
            {'Amplifier', [I 'Band-Limited Op-Amp'], parameters, {'L1', 's', 'L2', 'ground', 'R1', 'out'}}};
    case 'A3'
        device = {T.sine_signal('SignalX', 'u', 5, 0, 50, 0); T.voltage_source('SourceX', 'u', 'x')
            T.sine_signal('SignalY', 'w', 8, 0, 20, 0); T.voltage_source('SourceY', 'w', 'y')
            {'Multiplier', [I 'Multiplier'], {'A', '50', 'f_unit', 'Hz', 'f', '100'}, {'L1', 'x', 'L2', 'ground', 'L3', 'y', ...
                'L4', 'ground', 'L5', 'out', 'L6', 'ground', 'R1', 'out'}}};
    case 'A4'
        device = {T.sine_signal('Signal', 'u', 1, 0, 50, 0); T.voltage_source('Source', 'u', 's'); T.dc_voltage('Reference', 'r', 0.2)
            {'Comparator', [I 'Comparator'], {}, {'L1', 's', 'L2', 'r', 'R1', 'out'}}};
end
blocks = [device; {T.resistor('Load', 'out', 'ground', 1e3); T.voltage_sensor('Voltage', 'out', 'y1')}];
end

% 입력 용량 0, 전파 지연 1 µs (NOR만 0), V_OL 0.1 V.
function parameters = logic_parameters(delay_s)
parameters = {'C_IN', '0', 'Delay_unit', 's', 'Delay', delay_s, 'V_OL', '0.1'};
end

function blocks = gate_blocks(T, name)
L = 'ee_lib/Integrated Circuits/Logic/';
kinds = struct('L1', 'CMOS NOT', 'L2', 'CMOS Buffer', 'L3', 'CMOS AND', 'L4', 'CMOS NAND', 'L5', 'CMOS OR', 'L6', 'CMOS NOR', ...
    'L7', 'CMOS XOR', 'L8', 'Schmitt Trigger');
amplitude = 2.5;
if strcmp(name, 'L8')
    amplitude = 2;
end
delay = '1e-6';
if strcmp(name, 'L6')
    delay = '0';
end
blocks = {T.sine_signal('Signal1', 'u1', amplitude, 2.5, 2.5e3, 0.3); T.voltage_source('Source1', 'u1', 'in1')};
ports = {'L1', 'in1', 'R1', 'out'};
if ~any(strcmp(name, {'L1', 'L2', 'L8'}))
    blocks = [blocks; {T.sine_signal('Signal2', 'u2', amplitude, 2.5, 1.5e3, 1); T.voltage_source('Source2', 'u2', 'in2')}];
    ports = [ports, {'L2', 'in2'}];
end
blocks = [blocks; {{'Gate', [L kinds.(name)], logic_parameters(delay), ports}; T.resistor('Load', 'out', 'ground', 1e4)
    T.voltage_sensor('Voltage', 'out', 'y1')}];
end

function blocks = sequential_blocks(T, name)
L = 'ee_lib/Integrated Circuits/Logic/';
second_Hz = 1.5e3;
parameters = logic_parameters('1e-6');
ports = {'L1', 'in1', 'L2', 'in2', 'R1', 'q', 'R2', 'qn'};
switch name
    case {'S1', 'S2'}
        kind = 'D Flip-Flop';
        second_Hz = 3.7e3;
        edges = struct('S1', 'falling', 'S2', 'rising');
        parameters = [parameters, {'edgeTrigger', ['ee.enum.ic.edgeTrigger.' edges.(name)]}];
    case 'S3'
        kind = 'D Latch';
    case 'S4'
        kind = 'S-R Latch';
        ports = ports(1:6);
end
blocks = {T.sine_signal('Signal1', 'u1', 2.5, 2.5, 2.5e3, 0.3); T.voltage_source('Source1', 'u1', 'in1')
    T.sine_signal('Signal2', 'u2', 2.5, 2.5, second_Hz, 1); T.voltage_source('Source2', 'u2', 'in2')
    {'Logic', [L kind], parameters, ports}; T.resistor('Load1', 'q', 'ground', 1e4); T.voltage_sensor('Voltage1', 'q', 'y1')};
if ~strcmp(name, 'S4')
    blocks = [blocks; {T.resistor('Load2', 'qn', 'ground', 1e4); T.voltage_sensor('Voltage2', 'qn', 'y2')}];
end
end

function blocks = push_pull_blocks(T, name)
parameters = {'Delay_unit', 's', 'Delay', '25e-6'};
if strcmp(name, 'U1')
    drive = {T.sine_signal('Input', 'x', 4, 2.5, 5e3, 0); T.resistor('Load', 'j', 'ground', 1e3)};
else
    drive = {T.constant_signal('Input', 'x', 1); T.sine_signal('Signal', 'u', 9, 0, 5e3, 0); T.voltage_source('External', 'u', 'e')
        T.current_sensor('Current', 'e', 'm', 'y2'); T.resistor('Line', 'm', 'j', 20)};
end
blocks = [drive; {{'Output', 'ee_lib/Integrated Circuits/Push-Pull Output', parameters, {'L1', 'x', 'R1', 'j'}}
    T.voltage_sensor('Voltage', 'j', 'y1')}];
end

function blocks = signal_blocks(T, name)
I = 'ee_lib/Integrated Circuits/';
load = {T.resistor('Load', 'out', 'ground', 1e3); T.voltage_sensor('Voltage', 'out', 'y1')};
switch name(1)
    case 'O'
        parameters = {};
        control = T.sine_signal('Control', 'w', 200e-6, 300e-6, 300, 0);
        amplitude = 0.15;
        load_Ohm = 5e4;
        if strcmp(name, 'O2')
            parameters = {'model_dynamics', 'ee.enum.ic.transconductanceOpampDynamics.finite', 'f_unit', 'Hz', 'f', '2e3'};
            control = T.constant_signal('Control', 'w', 500e-6);
            amplitude = 0.05;
            load_Ohm = 1e4;
        end
        blocks = {T.sine_signal('Signal', 'u', amplitude, 0, 1e3, 0); T.voltage_source('Source', 'u', 's')
            T.current_sensor('InputCurrent', 's', 'p', 'y1'); control; T.current_source('ControlSource', 'w', 'c')
            {'Amplifier', [I 'Operational~Transconductance~Amplifier'], parameters, {'L1', 'p', 'L2', 'ground', 'R1', 'c', 'R2', 'out'}}
            T.resistor('Load', 'out', 'ground', load_Ohm); T.voltage_sensor('Voltage', 'out', 'y2')};
        return
    case 'V'
        switch name
            case 'V1'
                input = T.sine_signal('Signal', 'u', 0.8, 0.5, 50, 0);
                parameters = {'df_dv', '400', 'v_out', '2', 'r_out', '10'};
            case 'V2'
                input = T.ramp_signal('Signal', 'u', 0, 750);
                parameters = {'tabulated', 'ee.enum.ic.vcoFrequencyDependence.tabulated'};
            case 'V3'
                input = T.constant_signal('Signal', 'u', 0.9);
                parameters = {'df_dv', '400', 'model_dynamics', 'ee.enum.ic.vcoDynamics.yes', 'time_constant', '0.3e-3'};
        end
        device = {input; T.voltage_source('Source', 'u', 'in')
            {'Oscillator', [I 'Voltage-Controlled~Oscillator'], parameters, {'L1', 'in', 'L2', 'out', 'R1', 'ground', 'R2', 'ground'}}};
    case 'P'
        source = {'SourceFile', 'ee.ic.controlled_pwm_ps'};
        switch name
            case 'P1'
                device = {T.sine_signal('Signal', 'u', 2, 2.5, 200, 0.3); T.voltage_source('Source', 'u', 'ref')
                    {'Pwm', [I 'Controlled PWM~Voltage'], {'F', '1e4'}, {'L1', 'ref', 'L2', 'ground', 'R1', 'out', 'R2', 'ground'}}};
            case 'P2'
                device = {T.sine_signal('Signal', 'u', 0.7, 0.5, 300, 0)
                    {'Pwm', [I 'Controlled PWM~Voltage'], [source, {'pwm_or_av', 'ee.enum.pwm_or_av.averaged'}], ...
                        {'L1', 'u', 'R1', 'out', 'R2', 'ground'}}};
            case 'P3'
                device = {T.sine_signal('Signal', 'u', 0.6, 0.5, 1e3, 0)
                    {'Pwm', [I 'Controlled PWM~Voltage'], [source, {'F', '1e4', 'TD', '0.25e-3', 'pulse_width_offset', '5e-6', ...
                        'pulse_min', '10e-6'}], {'L1', 'u', 'R1', 'out', 'R2', 'ground'}}};
        end
end
blocks = [device; load];
end
