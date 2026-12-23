function result = simscape_lib_electrical_rest1(output_folder, selected, tolerance_factor)
% 작업 173 (정확도 감사 4차 ①): 전원, 스위치, 수동 소자, 부하, 고장 시험 모델을 Simscape Electrical (R2026a)로 풀어 CSV로 쓴다.
% 사례 이름은 '묶음_fixture 이름', 파일은 simscape_lib_electrical_<사례 이름>.csv다. 사용법은 배터리 스크립트와 같다:
%   (folder, names, factor)는 모두 선택이다. factor 0.1은 허용 오차를 10배 줄인다. 출력 인수가 있으면 모델만 만든다.
% 회로, 매개변수, 처음 값, 출력 순서, 시각은 benchmarks/lib_electrical/*_fixtures.jl과 같다. 풀이기는 simscape_record_tools.m에 있다.
%
% sources_W1p, W2p: fixture W1, W2에서 SPICE 사인 원천의 위상만 0으로 바꾼 사례다. SPICE Sinusoidal 원천 블록에 위상이 없다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   SPICE·교류 원천: L = [+], R = [−]. 공급 레일: 양 R = [단자], 음 L = [단자].
%   3상 원천 (Voltage, Programmable): L = [n], R = [~ (3상 묶음)]. Load Flow: L = [~], R = [n]. Phase Splitter: L = [~], R = [a, b, c].
%   스위치: L = [vT, 공통], R = [던짐...]. DPST·DPDT: L = [vT, 공통 1, 공통 2]. 3상 (펼친 포트)은 a, b, c 순서다.
%   계전기 (전기 제어, 표준 배치): L = [+, −], R = [S2, C, S1]. SPICE 제어 스위치: L = [1+, 2+], R = [1−, 2−].
%   다항식 원천: 제어 하나 L = [1+, +], R = [1−, −], 제어 둘 L = [1+, 1−, 2+, 2−], R = [+, −]. 퍼텐쇼미터: L = [L, W], R = [R, x]. 가변 C·L: L = [신호, +], R = [−].
%   가변 부하 (펼친 포트): L = [P, (Q), a, b, c], R = [n]. Fault: L = [+, F], R = [−, X]. Fault (3상): 신호 먼저, 그다음 a, b, c.

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'sources_W1p', 'sources_W2p', 'sources_W3', 'programmable_source_S1', 'programmable_source_S2', ...
    'programmable_source_T1', 'programmable_source_T2', 'polynomial_sources_Q1', 'load_flow_source_W1', 'load_flow_source_Z1', ...
    'switches_X1', 'switches_X2', 'switches_X3', 'switches_X4', ...
    'passives_P1', 'passives_P2', 'passives_P3', 'passives_P4', 'passives_P5', 'passives_P6', 'passives_P7', 'passives_P8', ...
    'special_passives_X1', 'special_passives_X2', 'special_passives_S1', 'special_passives_S2', 'special_passives_D1', ...
    'special_passives_D2', 'variable_loads_V1', 'variable_loads_V2', 'variable_loads_V3', ...
    'constant_current_load_C1', 'constant_current_load_C2', 'constant_current_load_C3', 'faults_F1', 'faults_F2', 'faults_F3', ...
    'nonlinear_inductor_N1', 'nonlinear_inductor_N2', 'nonlinear_inductor_N3', 'nonlinear_inductor_N4'};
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
    case 'sources'
        blocks = source_blocks(T, name);
        times = [0.04, 400];
    case 'programmable_source'
        blocks = programmable_blocks(T, name);
        times = [0.1, 50];
    case 'polynomial_sources'
        blocks = polynomial_blocks(T);
        times = [0.1, 200];
    case 'load_flow_source'
        blocks = load_flow_blocks(T, name);
        times = [0.06, 60];
    case 'switches'
        blocks = switch_blocks(T, name);
        times = struct('X1', [1, 101], 'X2', [1, 100], 'X3', [0.06, 600], 'X4', [0.04, 400]).(name);
    case 'passives'
        blocks = passive_blocks(T, name);
        times = struct('P1', [1, 100], 'P2', [1, 100], 'P3', [1, 100], 'P4', [0.02, 100], 'P5', [0.02, 100], ...
            'P6', [0.02, 100], 'P7', [0.02, 100], 'P8', [0.5, 100]).(name);
    case 'special_passives'
        blocks = special_passive_blocks(T, name);
        times = struct('X1', [5e-3, 500], 'X2', [5e-3, 500], 'S1', [2, 400], 'S2', [2, 400], 'D1', [0.04, 400], ...
            'D2', [0.04, 400]).(name);
    case 'variable_loads'
        blocks = variable_load_blocks(T, name);
        times = [0.5, 1000];
    case 'constant_current_load'
        blocks = current_load_blocks(T, name);
        times = [0.06, 600];
    case 'faults'
        blocks = fault_blocks(T, name);
        times = [0.1, 1000];
    case 'nonlinear_inductor'
        blocks = nonlinear_inductor_blocks(T, name);
        times = [0.06, 600];
end
case_data = struct('blocks', {blocks}, 'stop_s', times(1), 'steps', times(2));
if strcmp(key, 'constant_current_load_C3')
    case_data.prepare = @add_open_fault;
end
if any(strcmp(key, {'faults_F2', 'faults_F3'}))
    % 고장 저항 1 mΩ과 문턱 사건에서 RelTol 1e-9 이하는 걸음이 반올림 한계까지 줄어 끝나지 않는다.
    case_data.options = {'Solver', 'ode23t', 'RelTol', '1e-8', 'AbsTol', '1e-10'};
end
end

% ---------------------------------------------------------------------------------------------------------------
% 전원

function blocks = source_blocks(T, name)
S = 'ee_lib/Additional~Components/SPICE Sources/';
if strcmp(name, 'W3')
    blocks = {{'Source', [S 'Pulse Voltage Source'], pulse_parameters('V'), {'L1', 's', 'R1', 'ground'}}
        T.resistor('Resistor', 's', 'c', 1e3); T.capacitor('Capacitor', 'c', 'ground', 1e-6, 0)
        T.voltage_sensor('Sensor', 'c', 'y1')};
    return
end
voltage = strcmp(name, 'W1p');
if voltage
    quantity = 'V';
    word = 'Voltage';
    load_Ohm = 1;
    ports = @(node) {'L1', node, 'R1', 'ground'};
    main = {'ee_lib/Sources/Voltage Source', {'dc_voltage', '1', 'ac_voltage', '2', 'ac_shift', 'pi/6', 'ac_frequency', '50'}};
else
    quantity = 'I';
    word = 'Current';
    load_Ohm = 2;
    % SPICE 전류원의 전류는 − 단자 (R1)로 나온다 (SPICE 약속). Nuri의 전류원은 모두 + 포트로 나오므로 R1을 절점에 잇는다.
    % 교류 Current Source만 + 단자 (L1)로 나온다.
    ports = @(node) {'L1', 'ground', 'R1', node};
    main = {'ee_lib/Sources/Current Source', {'dc_current', '1', 'ac_current', '2', 'ac_shift', 'pi/6', 'ac_frequency', '50'}};
end
if voltage
    list_name = 'VOLTlist';
else
    list_name = 'CURRlist';
end
q = quantity;
% 구간 선형 원천 블록에는 반복이 없다. fixture의 15 ms 표 [0, 2, -1, 1]을 40 ms까지 풀어 적는다 (뛰는 곳은 1 ns 기울기).
% 뛰는 시각의 값은 Nuri와 같게 둔다: 15 ms에는 앞 값 1, 30 ms에는 뒤 값 0.
pwl_times = '[0, 5, 10, 15, 15 + 1e-6, 20, 25, 30 - 1e-6, 30, 35, 40]*1e-3';
pwl_values = '[0, 2, -1, 1, 0, 2, -1, 1, 0, 2, -1]';
specs = {
    main
    {[S 'Pulse ' word ' Source'], pulse_parameters(q)}
    {[S 'Piecewise Linear~' word ' Source'], {'TIMElist', pwl_times, list_name, pwl_values}}
    {[S 'Sinusoidal ' word '~Source'], {[q 'O'], '0.5', [q 'A'], '2', 'FREQ', '100', 'TD', '2e-3', 'DF', '50'}}
    {[S 'Exponential ' word '~Source'], {[q '1'], '0', [q '2'], '3', 'TDR', '1e-3', 'TR', '2e-3', 'TDF', '0.02', 'TF', '5e-3'}}
    {[S 'SFFM ' word ' Source'], {[q 'O'], '0.2', [q 'A'], '1', 'FC', '200', 'MI', '2', 'FS', '25'}}
    {[S 'DC ' word ' Source'], {'DC', '1.5'}}
    };
blocks = {};
for k = 1:numel(specs)
    node = sprintf('n%d', k);
    source_ports = ports(node);
    if k == 1
        source_ports = {'L1', node, 'R1', 'ground'};
    end
    blocks = [blocks; {{sprintf('Source%d', k), specs{k}{1}, specs{k}{2}, source_ports}
        T.resistor(sprintf('Load%d', k), node, 'ground', load_Ohm)
        T.voltage_sensor(sprintf('Sensor%d', k), node, sprintf('y%d', k))}]; %#ok<AGROW>
end
if voltage
    blocks = [blocks; {{'Positive', 'ee_lib/Sources/Positive Supply Rail', {'v0', '15'}, {'R1', 'p'}}
        T.resistor('PositiveLoad', 'p', 'ground', 10); T.voltage_sensor('PositiveSensor', 'p', 'y8')
        {'Negative', 'ee_lib/Sources/Negative Supply Rail', {'v0', '-12'}, {'L1', 'm'}}
        T.resistor('NegativeLoad', 'm', 'ground', 10); T.voltage_sensor('NegativeSensor', 'm', 'y9')}];
end
end

function parameters = pulse_parameters(q)
parameters = {[q '1'], '0', [q '2'], '5', 'TD', '1e-3', 'TR', '1e-3', 'TF', '2e-3', 'PW', '3e-3', 'PER', '10e-3'};
end

function blocks = programmable_blocks(T, name)
E = 'ee.enum.timechanging.';
switch name
    case 'S1'
        parameters = {'magnitude_type', [E 'ramp'], 'ac_magnitude', '100', 'magn_ramp', '500', 'magn_t1', '0.02', 'magn_t2', '0.06', ...
            'frequency_type', [E 'step'], 'ac_frequency', '60', 'freq_step', '20', 'freq_t1', '0.03', 'freq_t2', '0.07', ...
            'dc_type', [E 'modulation'], 'dc_voltage', '0', 'dc_modu_magn', '10', 'dc_modu_freq', '25', 'dc_t1', '0.01', ...
            'dc_t2', '0.09'};
    case 'S2'
        parameters = {'phase_type', [E 'modulation'], 'ac_shift', '30', 'phase_modu_magn', '20', 'phase_modu_freq', '15', ...
            'phase_t1', '0.02', 'phase_t2', '0.08', 'magnitude_type', [E 'step'], 'ac_magnitude', '100', 'magn_step', '-30', ...
            'magn_t1', '0.04', 'magn_t2', '0.1', 'harmonic_option', '1', 'harmonic_orders', '[3, 5]', ...
            'harmonic_ratios', '[0.2, 0.1]', 'harmonic_shifts', '[0, 45]', 'harmonic_t1', '0.05', 'dc_type', [E 'ramp'], ...
            'dc_voltage', '0', 'dc_ramp', '200', 'dc_t1', '0.06', 'dc_t2', '0.08'};
    case 'T1'
        parameters = {'vline_rms', '400', 'frequency_type', [E 'ramp'], 'freq', '50', 'freq_ramp', '200', 'freq_t1', '0.02', ...
            'freq_t2', '0.08', 'magnitude_type', [E 'modulation'], 'magn_modu_magn', '50', 'magn_modu_freq', '10', ...
            'magn_t1', '0.01', 'magn_t2', '0.09', 'impedance_option', '1', 'SShortCircuit', '1e6', 'XR', '15', 'G_parasitic', '0'};
    case 'T2'
        parameters = {'vline_rms', '400', 'freq', '50', 'phase_type', [E 'step'], 'phase_step', '30', 'phase_t1', '0.04', ...
            'phase_t2', '0.1', 'harmonic_option', '1', 'harmonic_orders', '[5, 7, 3]', 'harmonic_ratios', '[0.1, 0.08, 0.05]', ...
            'harmonic_shifts', '[0, 0, 0]', 'harmonic_sequences', '[2, 1, 0]', 'impedance_option', '0'};
end
if name(1) == 'S'
    blocks = {{'Source', 'ee_lib/Sources/Programmable Voltage~Source', parameters, {'L1', 'p', 'R1', 'ground'}}
        T.current_sensor('Current', 'p', 'x', 'y1'); T.resistor('Resistor', 'x', 'y', 10)
        T.inductor('Inductor', 'y', 'ground', 0.01, 0); T.voltage_sensor('Voltage', 'p', 'y2')};
else
    blocks = three_phase_load(T, 'ee_lib/Sources/Programmable Voltage~Source~(Three-Phase)', parameters, {'L1', 'ground', 'R1', 'abc'});
end
end

% 3상 원천 → 상마다 전류 센서 → R 10 Ω → L 10 mH → 접지. 출력 [i_a, i_b, i_c].
function blocks = three_phase_load(T, library, parameters, ports)
blocks = {{'Source', library, parameters, ports}; splitter('Splitter', 'abc', {'a', 'b', 'c'})};
phases = 'abc';
for k = 1:3
    p = phases(k);
    blocks = [blocks; {T.current_sensor(['Current' p], p, ['x' p], sprintf('y%d', k))
        T.resistor(['Resistor' p], ['x' p], ['z' p], 10); T.inductor(['Inductor' p], ['z' p], 'ground', 0.01, 0)}]; %#ok<AGROW>
end
end

function block = splitter(name, bundle, nodes)
block = {name, 'ee_lib/Connectors &~References/Phase Splitter', {}, {'L1', bundle, 'R1', nodes{1}, 'R2', nodes{2}, 'R3', nodes{3}}};
end

function block = three_phase_source(line_V)
block = {'Source', 'ee_lib/Sources/Voltage~Source~(Three-Phase)', {'vline_rms', num2str(line_V, 17), 'freq', '50', ...
    'impedance_option', '0'}, {'L1', 'ground', 'R1', 'abc'}};
end

function blocks = load_flow_blocks(T, name)
E = 'ee.enum.sources.';
common = {'VRated', '400', 'freq', '50'};
if strcmp(name, 'W1')
    parameters = [{'source_type', [E 'load_flow_source_type.Swing'], 'v_pu', '1.02', ...
        'impedance_option', [E 'load_flow_source_impedance.None']}, common];
else
    parameters = [{'source_type', [E 'load_flow_source_type.Time'], 'v_pu_src', '0.98', 'shift_src', '20', ...
        'impedance_option', [E 'load_flow_source_impedance.XRratio'], 'SShortCircuit', '1e6', 'XR', '15', 'G_parasitic', '0'}, common];
end
blocks = three_phase_load(T, 'ee_lib/Sources/Load Flow Source', parameters, {'L1', 'abc', 'R1', 'ground'});
end

function blocks = polynomial_blocks(T)
S = 'ee_lib/Additional~Components/SPICE Sources/';
kinds = {'PVCVS', 'PVCCS', 'PCCVS', 'PCCCS', 'PVCVS2', 'PVCCS2', 'PCCVS2', 'PCCCS2'};
blocks = {T.sine_signal('Control1', 'u1', 2, 0, 50, 0); T.sine_signal('Control2', 'u2', 1, 1, 30, 0)
    T.voltage_source('Source1', 'u1', 'c1'); T.voltage_source('Source2', 'u2', 'c2')};
for k = 1:numel(kinds)
    kind = kinds{k};
    node = sprintf('o%d', k);
    two = kind(end) == '2';
    control = {'c1', 'c2'};
    coefficients = '[0.5, 1, 0.3]';
    if two
        coefficients = '[0.1, 1, -0.5, 0.2, 0.3, 0.1]';
    end
    if kind(2) == 'C'
        % 전류 제어: 원천 → 2 Ω → 제어 단락.
        for c = 1:1 + two
            shorted = sprintf('%si%d', kind, c);
            blocks{end + 1, 1} = T.resistor([kind sprintf('R%d', c)], control{c}, shorted, 2); %#ok<AGROW>
            control{c} = shorted;
        end
    end
    % 제어 하나짜리 블록은 포트가 위 (L = [1+, 출력 +])와 아래 (R = [1−, 출력 −])에 있다.
    ports = {'L1', control{1}, 'L2', node, 'R1', 'ground', 'R2', 'ground'};
    if two
        ports = {'L1', control{1}, 'L2', 'ground', 'L3', control{2}, 'L4', 'ground', 'R1', node, 'R2', 'ground'};
    end
    blocks = [blocks; {{kind, [S kind], {'PEES', coefficients}, ports}; T.resistor([kind 'Load'], node, 'ground', 1)
        T.voltage_sensor([kind 'Sensor'], node, sprintf('y%d', k))}]; %#ok<AGROW>
end
end

% ---------------------------------------------------------------------------------------------------------------
% 스위치

function blocks = switch_blocks(T, name)
S = 'ee_lib/Switches & Breakers/';
switch name
    case 'X1'
        X = {'port_option', 'ee.enum.threePhasePort.expanded'};
        two = {'R_closed', '0.01', 'G_open', '1e-8'};
        % 두 갈래 스위치의 블록은 신호가 문턱보다 크면 아래쪽 던짐 포트 (R2)에 붙는다. Nuri의 던짐 1이 그 포트다.
        % {이름, 블록, 매개변수, 공통 포트 수, 던짐 포트의 순서 (Nuri 출력 순서), 신호}
        specs = {
            {'spdt', 'SPDT Switch', two, 1, [2, 1], 'u'}
            {'dpst', 'DPST Switch', two, 2, 1:2, 'u'}
            {'dpdt', 'DPDT Switch', two, 2, [2, 1, 4, 3], 'u'}
            {'spst3', 'SPST Switch~(Three-Phase)', [X, two], 3, 1:3, 'u'}
            {'spdt3', 'SPDT Switch~(Three-Phase)', [X, two], 3, [2, 1, 4, 3, 6, 5], 'u'}
            {'breaker', 'Circuit Breaker', two, 1, 1, 'u'}
            {'spmt', 'SPMT Switch', [{'number_throws', 'ee.enum.switches.numberThrows.three'}, two], 1, 1:3, 'u3'}
            };
        blocks = {T.dc_voltage('Supply', 's', 10); T.ramp_signal('Ramp', 'u', 0, 1); T.ramp_signal('FastRamp', 'u3', 0, 3)};
        output = 0;
        for k = 1:numel(specs)
            spec = specs{k};
            ports = {'L1', spec{6}};
            for c = 1:spec{4}
                ports = [ports, {sprintf('L%d', c + 1), 's'}]; %#ok<AGROW>
            end
            for r = spec{5}
                node = sprintf('%s_%d', spec{1}, r);
                output = output + 1;
                ports = [ports, {sprintf('R%d', r), node}]; %#ok<AGROW>
                blocks = [blocks; {T.resistor([node 'Load'], node, 'ground', 10)
                    T.voltage_sensor([node 'Sensor'], node, sprintf('y%d', output))}]; %#ok<AGROW>
            end
            blocks{end + 1, 1} = {spec{1}, [S spec{2}], spec{3}, ports}; %#ok<AGROW>
        end
    case 'X2'
        blocks = {T.dc_voltage('Supply', 's', 3)
            % 2 A에서 1 s 뒤에 끊어지는 점 (I²t = 4 A²s)을 넣는다.
            {'Fuse', [S 'Fuse'], {'prm', '2', 'I_rated', '1', 'melt_margin', '1', 'I2t', '4', 'R_closed', '0.01', ...
                'G_open', '1e-8'}, {'L1', 's', 'R1', 'a'}}
            T.resistor('Load', 'a', 'ground', 1); T.voltage_sensor('Sensor', 'a', 'y1')};
    case 'X3'
        relay = {'block_choices', 'ee.enum.controlport.elec', 'R_closed', '0.01', 'G_open', '1e-8', 'V_rated', '10', ...
            'V_energize', '50', 'V_deenergize', '20', 'l_winding', '0.1', 'r_winding', '100'};
        blocks = {T.sine_signal('Signal', 'u', 10, 0, 50, 0); T.voltage_source('CoilSource', 'u', 'c')
            T.current_sensor('CoilCurrent', 'c', 'cp', 'y1'); T.dc_voltage('ContactSource', 'k', 5)
            {'Relay', [S 'Relays/SPDT Relay'], relay, {'L1', 'cp', 'L2', 'ground', 'R1', 'no', 'R2', 'k', 'R3', 'nc'}}
            T.resistor('LoadOpen', 'no', 'ground', 10); T.voltage_sensor('SensorOpen', 'no', 'y2')
            T.resistor('LoadClosed', 'nc', 'ground', 10); T.voltage_sensor('SensorClosed', 'nc', 'y3')};
    case 'X4'
        P = 'ee_lib/Additional~Components/SPICE Passives/';
        blocks = {T.sine_signal('Signal', 'u', 2, 0, 50, 0); T.voltage_source('Control', 'u', 'v')
            T.resistor('ControlResistor', 'v', 'ic', 2); T.dc_voltage('Supply', 's', 5)
            {'VoltageSwitch', [P 'Voltage-Controlled~Switch'], {'SWITCH_model', 'ee.enum.switches.switchModelVoltage.transition', ...
                'VT', '0.5', 'VH', '0.2', 'RON', '1', 'ROFF_res', '1e6', 'ROFF', '1e6'}, {'L1', 'v', 'L2', 's', 'R1', 'ground', 'R2', 'a'}}
            {'CurrentSwitch', [P 'Current-Controlled~Switch'], {'SWITCH_model', 'ee.enum.switches.switchModel.transition', ...
                'IT', '0.2', 'IH', '0.1', 'RON', '1', 'ROFF_res', '1e6', 'ROFF', '1e6'}, {'L1', 'ic', 'L2', 's', 'R1', 'ground', 'R2', 'b'}}
            T.resistor('LoadA', 'a', 'ground', 10); T.voltage_sensor('SensorA', 'a', 'y1')
            T.resistor('LoadB', 'b', 'ground', 10); T.voltage_sensor('SensorB', 'b', 'y2')};
end
end

% ---------------------------------------------------------------------------------------------------------------
% 수동 소자

% P1, P2: 방정식 선택 1은 저장량 식 (i = d(Cv)/dt, v = d(Li)/dt)이고 Nuri가 이 식이다. 가변 커패시터의 블록 기본값은 2 (i = C dv/dt)다.
function blocks = passive_blocks(T, name)
P = 'ee_lib/Passive/';
switch name
    case 'P1'
        blocks = {T.constant_signal('Current', 'i', 1e-3); T.current_source('Source', 'i', 'a')
            T.ramp_signal('Capacitance', 'c0', 1e-6, -1e-6)
            % 블록이 t = 1 s에 C 신호 0으로 나누어 멈추므로 신호를 0.1 µF에서 자른다. 블록의 C_min (0.4 µF)보다 작아 해는 같다.
            {'Limit', 'fl_lib/Physical Signals/Nonlinear Operators/PS Saturation', {'upper_limit', '1', 'lower_limit', '1e-7'}, ...
                {'L1', 'c0', 'R1', 'c'}}
            {'Capacitor', [P 'Variable Capacitor'], {'prm', '1', 'Cmin', '0.4e-6'}, {'L1', 'c', 'L2', 'a', 'R1', 'ground'}}
            T.voltage_sensor('Sensor', 'a', 'y1')};
        return
    case 'P2'
        blocks = {T.dc_voltage('Source', 's', 2); T.ramp_signal('Inductance', 'l', 1e-3, -1e-3)
            {'Inductor', [P 'Variable Inductor'], {'prm', '1', 'Lmin', '0.2e-3'}, {'L1', 'l', 'L2', 's', 'R1', 'a'}}
            T.current_sensor('Sensor', 'a', 'ground', 'y1')};
        return
    case 'P3'
        blocks = {T.dc_voltage('Source', 's', 10); T.ramp_signal('Position', 'x', 0, 1.2)
            {'Potentiometer', [P 'Potentiometer'], {'R0', '1e3', 'Rw', '1'}, {'L1', 's', 'L2', 'w', 'R1', 'ground', 'R2', 'x'}}
            T.resistor('Load', 'w', 'ground', 500); T.voltage_sensor('Sensor', 'w', 'y1')};
        return
    case 'P8'
        blocks = {T.dc_voltage('Source', 's', 12)
            {'Lamp', [P 'Incandescent Lamp'], {'R0', '1.2', 'R1', '12', 'Vrated', '12', 'alpha', '4.5e-3', 'tc', '100'}, ...
                {'L1', 's', 'R1', 'a'}}
            T.current_sensor('Sensor', 'a', 'ground', 'y1')};
        return
    case 'P4'
        amplitude = 10;
        series_Ohm = 2;
        load = {'Load', [P 'Constant Current~Load'], {'consumed_current', '1', 'min_supply_voltage', '3'}, {'L1', 'a', 'R1', 'ground'}};
    case 'P5'
        amplitude = 10;
        series_Ohm = 1;
        load = {'Load', [P 'Constant Power Load'], {'consumed_power', '4', 'min_supply_voltage', '2'}, {'L1', 'a', 'R1', 'ground'}};
    case 'P6'
        amplitude = 20;
        series_Ohm = 10;
        load = {'Load', [P 'Varistor'], {'vclamp', '5', 'roff', '1e4', 'ron', '1', 'rseries', '0', 'c', '0'}, {'L1', 'a', 'R1', 'ground'}};
    case 'P7'
        % Nuri: i = v/R_off + I_ref (v/V_ref)^α. 블록: 누설 저항 구간과 거듭제곱 구간이 v_ln에서 이어진다.
        % 거듭제곱 계수 k는 업턴 저항이 정한다: k α v_nu^(α−1) = 1/R_upturn. k = I_ref/V_ref^α가 되게 R_upturn을 정하고,
        % 두 이음 전압은 쓰는 범위 (20 V) 밖과 1 V에 둔다. 누설 항은 1 V 위에서 늘지 않으므로 완전히 같은 식은 아니다.
        amplitude = 20;
        series_Ohm = 10;
        load = {'Load', [P 'Varistor'], {'prm', 'ee.enum.passive.varistor.varistorParameterization.powerLaw', ...
            'vln', '1', 'vnu', '100', 'rUpturn', '1/(1e-3/10^8*8*100^7)', 'rLeak', '1e6', 'alphaNormal', '8', 'rseries', '0', 'c', '0'}, ...
            {'L1', 'a', 'R1', 'ground'}};
end
blocks = {T.sine_signal('Signal', 'u', amplitude, 0, 50, 0); T.voltage_source('Source', 'u', 's')
    T.resistor('Series', 's', 'a', series_Ohm); load; T.voltage_sensor('Sensor', 'a', 'y1')};
end

function blocks = special_passive_blocks(T, name)
P = 'ee_lib/Passive/';
switch name(1)
    case 'X'
        % X1: Q = 50은 저항 R1 = 1/(2π f_s C1 Q)로 넣는다. 블록의 Q 선택은 가려진 L1 기본값 (6742 H)으로 R1을 구하기 때문이다.
        common = {'C1_unit', 'F', 'C1', '1e-6', 'C0_unit', 'F', 'C0', '4.7e-6'};
        if strcmp(name, 'X1')
            parameters = [{'param', '1', 'Fs_unit', 'Hz', 'Fs', '1e3', 'param_R1', '1', 'R1_unit', 'Ohm', ...
                'R1', '1/(2*pi*1e3*1e-6)/50'}, common];
        else
            parameters = [{'param', '2', 'Fa_unit', 'Hz', 'Fa', '1.1e3', 'CL_unit', 'F', 'CL', '2e-6', 'param_R1', '1', ...
                'R1_unit', 'Ohm', 'R1', '5'}, common];
        end
        blocks = {T.sine_signal('Signal', 'u', 2, 0, 1e3, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Series', 's', 'a', 50)
            T.current_sensor('Current', 'a', 'b', 'y1'); {'Crystal', [P 'Crystal'], parameters, {'L1', 'b', 'R1', 'ground'}}
            T.voltage_sensor('Voltage', 'b', 'y2')};
    case 'S'
        parameters = {'N_series', '2', 'N_parallel', '3', 'R_discharge', '500'};
        if strcmp(name, 'S1')
            initial_V = 0;
            drive = {T.sine_signal('Signal', 'u', 2, 0, 0.5, 0); T.current_source('Source', 'u', 'p')};
        else
            initial_V = 2;
            drive = {T.resistor('Load', 'p', 'ground', 5)};
        end
        for k = 1:3
            parameters = [parameters, T.high_target(sprintf('vc%d', k), initial_V)]; %#ok<AGROW>
        end
        blocks = [drive; {{'Supercapacitor', [P 'Supercapacitor'], parameters, {'L1', 'p', 'R1', 'ground'}}
            T.voltage_sensor('Voltage', 'p', 'y1')}];
    case 'D'
        parameters = {'R0', '100'};
        if strcmp(name, 'D2')
            parameters = [parameters, {'enable_R_tol', 'ee.enum.toleranceApplication.applyMax', 'prm', ...
                'ee.enum.passive.simplifiedAdvanced.advanced', 'p2', '0.1', 'theta2', '0.5', 'p3', '0.3', 'theta3', '0.2'}];
        end
        blocks = {T.sine_signal('Signal', 'u', 12, 0, 50, 0); T.voltage_source('Source', 'u', 's')
            T.current_sensor('Current', 's', 'p', 'y1')
            {'Resistor', [P 'Diffusion Resistor'], parameters, {'L1', 'p', 'R1', 'ground'}}};
end
end

function blocks = nonlinear_inductor_blocks(T, name)
amplitudes = struct('N1', 0.5, 'N2', 0.2, 'N3', 0.15, 'N4', 0.15);
options = struct('N1', '1', 'N2', '2', 'N3', '3', 'N4', '4');
parameters = {'parameterization_option', options.(name)};
if strcmp(name, 'N3')
    parameters = [parameters, {'i_L0', '0.5'}];
end
blocks = {T.sine_signal('Signal', 'u', amplitudes.(name), 0, 50, 0); T.voltage_source('Source', 'u', 's')
    T.current_sensor('Current', 's', 'x', 'y1'); T.resistor('Series', 'x', 'p', 1)
    {'Inductor', 'ee_lib/Passive/Nonlinear Inductor', parameters, {'L1', 'p', 'R1', 'ground'}}};
end

% ---------------------------------------------------------------------------------------------------------------
% 3상 부하와 고장

function blocks = variable_load_blocks(T, name)
P = 'ee_lib/Passive/RLC Assemblies/';
common = {'port_option', 'ee.enum.threePhasePort.expanded', 'VRated', '400', 'Pmin', '3e3'};
extra = {};
switch name
    case 'V1'
        load = {'Load', [P 'Wye-Connected~Variable Load'], common, ...
            {'L1', 'P', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'ground'}};
    case 'V2'
        load = {'Load', [P 'Delta-Connected~Variable Load'], common, {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'P'}};
    case 'V3'
        load = {'Load', [P 'Wye-Connected~Variable Load~(lagging)'], [common, {'FRated', '50', 'Qmin', '1e3', 'G_parasitic', '1e-6', ...
            'Phi_specify', 'on', 'Phi_priority', 'High', 'Phi', '[0, 0, 0]'}], ...
            {'L1', 'P', 'L2', 'Q', 'L3', 'a', 'L4', 'b', 'L5', 'c', 'R1', 'ground'}};
        extra = {T.sine_signal('Reactive', 'Q', 1.5e3, 2e3, 3, 0.3)};
end
blocks = [{three_phase_source(400); splitter('Splitter', 'abc', {'sa', 'sb', 'c'})
    T.current_sensor('CurrentA', 'sa', 'a', 'y1'); T.current_sensor('CurrentB', 'sb', 'b', 'y2')
    T.sine_signal('Power', 'P', 3e3, 5e3, 2, 0); load}; extra];
end

function blocks = current_load_blocks(T, name)
if strcmp(name, 'C2')
    line_V = 8;
    current_A = '2';
else
    line_V = 400;
    current_A = '20';
end
blocks = {three_phase_source(line_V); splitter('Splitter', 'abc', {'sa', 'sb', 'sc'})
    T.current_sensor('CurrentA', 'sa', 'ta', 'y1'); T.current_sensor('CurrentB', 'sb', 'tb', 'y2')
    T.resistor('LineA', 'ta', 'a', 0.5); T.resistor('LineB', 'tb', 'b', 1); T.resistor('LineC', 'sc', 'c', 1.5)
    {'Load', 'ee_lib/Passive/Constant Current~Load (Three-Phase)', {'consumed_current_rms', current_A, 'Vline_rms_min', '10'}, ...
        {'L1', 'load'}}; splitter('LoadSplitter', 'load', {'a', 'b', 'c'})};
end

% 개방 고장은 블록 대화 상자가 아니라 Simscape 고장 (Simulink Fault Analyzer)으로 넣는다. 저장된 모델에만 넣을 수 있다.
function add_open_fault(model)
folder = tempname;
mkdir(folder);
save_system(model, fullfile(folder, [model '.slx']));
fault = Simulink.fault.addFault([model '/Load']);
addBehavior(fault, 'nuri_fault_model', 'FaultModelDir', folder);
fault.TriggerType = 'Timed';
fault.StartTime = 0.03055;
set_param(getBehavior(fault), 'open_conductance', '1e-4');
activate(fault);
Simulink.fault.injection(model, true);
end

function blocks = fault_blocks(T, name)
yes = 'ee.enum.enable.yes';
if strcmp(name, 'F1')
    fault = {'R_faulted', '0.5', 'enable_temporal_fault', yes, 't_fault', '0.02005', 'fault_duration', '0.03'};
    blocks = {T.sine_signal('Signal', 'u', 325, 0, 50, 0); T.voltage_source('Source', 'u', 's'); T.resistor('Resistor', 's', 'r', 1)
        T.inductor('Inductor', 'r', 'l', 5e-3, 0); T.current_sensor('Current', 'l', 'm', 'y1'); T.resistor('Load', 'm', 'ground', 10)
        {'Fault', 'ee_lib/Utilities/Fault', fault, {'L1', 'm', 'R1', 'ground', 'R2', 'y2'}}};
    return
end
common = {'port_option', 'ee.enum.threePhasePort.expanded', 'exposemeasurement', 'ee.enum.exposemeasurement.visible', ...
    'enable_external_fault', 'ee.enum.external_fault.visible', 'G_parasitic', '1e-6'};
if strcmp(name, 'F2')
    fault = [common, {'fault_type_option', 'ee.enum.fault_type_option.abg', 'fault_resettable', yes}];
else
    fault = [common, {'fault_type_option', 'ee.enum.fault_type_option.abc', 'R_pn_fault', '0.2'}];
end
blocks = {three_phase_source(400); splitter('Splitter', 'abc', {'sa', 'sb', 'sc'}); T.sine_signal('Control', 'F', 1, 0, 10, 0)
    {'Fault', 'ee_lib/Utilities/Fault (Three-Phase)', fault, {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'F', 'R1', 'y4'}}};
phases = 'abc';
for k = 1:3
    p = phases(k);
    blocks = [blocks; {T.resistor(['Resistor' p], ['s' p], ['r' p], 0.5); T.inductor(['Inductor' p], ['r' p], ['l' p], 2e-3, 0)
        T.current_sensor(['Current' p], ['l' p], p, sprintf('y%d', k)); T.resistor(['Load' p], p, 'ground', 10)}]; %#ok<AGROW>
end
end
