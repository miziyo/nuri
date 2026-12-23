function result = simscape_lib_remaining(output_folder, selected, tolerance_factor)
% 작업 176 (정확도 감사 7차): 앞의 묶음에 없던 시험 모델과 블록을 Simscape로 푼다.
% 사용법, 파일 이름, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
%
% electrical_three_phase_T1~T6: benchmarks/lib_electrical/three_phase_fixtures.jl과 같은 회로 (306b).
% electrical_three_phase_N1: 크기가 다른 세 상 전압 (100, 60, 30 V, 50 Hz) → RLC 직렬 RL (10 Ω, 20 mH) → Neutral Port → 5 Ω → 접지.
%   출력 [i_a, i_b, i_c, 중성점 전압]. 306b에는 Neutral Port의 벤치마크가 없어서 더했다.
% absolute_reference_G1, MA1, P1: 압력 입력 저장조와 Absolute Reference 사이의 압력·온도 (2상은 압력·내부 에너지) 차이.
% valve_actuators_FF1, FF2: 질량 유량 원천 → Spool Orifice Flow Force (IL) → 저장조. 출력 힘 [N]. FF2는 음의 방향이다.
% valve_actuators_PA1, PA2: Proportional Valve Actuator에 사인 명령 (8, 14). 출력 위치 [m]. PA2는 행정에서 잘린다.
% clutch C6 (032)는 없다. 브레이크가 고정점에 잠기는 순간 (2.216 s) Simscape의 초기화가 실패한다. 같은 블록을 C5가 덮는다.
% 비교는 benchmarks/compare/simscape_remaining.jl이 한다.
%
% 포트: 3상 원천 L = [n], R = [~]. 조절 3상 원천 L = [신호, n], R = [~]. RLC L = [~], R = [~]. Δ 부하 L = [~]. Y 부하 L = [~], R = [n].
%   Phase Permute L = [~], R = [~]. Neutral Port L = [~], R = [n].

T = simscape_record_tools();
prefix = 'simscape_lib_';
names = {'electrical_three_phase_T1', 'electrical_three_phase_T2', 'electrical_three_phase_T3', 'electrical_three_phase_T4', ...
    'electrical_three_phase_T5', 'electrical_three_phase_T6', 'electrical_three_phase_N1', 'absolute_reference_G1', ...
    'absolute_reference_MA1', 'absolute_reference_P1', 'valve_actuators_FF1', 'valve_actuators_FF2', 'valve_actuators_PA1', ...
    'valve_actuators_PA2'};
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
name = key(separator + 1:end);
switch key(1:separator - 1)
    case 'electrical_three_phase'
        blocks = three_phase_blocks(T, name);
        times = struct('T1', [0.1, 400], 'T2', [0.05, 500], 'T3', [0.1, 400], 'T4', [0.1, 500], 'T5', [0.05, 200], ...
            'T6', [0.05, 200], 'N1', [0.1, 400]).(name);
    case 'absolute_reference'
        blocks = reference_blocks(name);
        times = [1, 100];
    case 'valve_actuators'
        load_system('SimscapeFluids_lib');
        blocks = actuator_blocks(T, name);
        times = [1, 400];
end
case_data = struct('blocks', {blocks}, 'stop_s', times(1), 'steps', times(2));
end

% ---------------------------------------------------------------------------------------------------------------
% 3상

function blocks = three_phase_blocks(T, name)
C = 'ee_lib/Connectors &~References/';
P = 'ee_lib/Passive/RLC Assemblies/';
S = 'ee_lib/Sources/';
values = {'parameterization', 'ee.enum.rlc.parameterization.direct'};
structure = @(parameter, text) {parameter, ['ee.enum.rlc.structure.' text]};
switch name
    case 'T1'
        parameters = [values, structure('component_structure', 'SeriesRL'), {'R', '10', 'L', '0.02'}];
        blocks = [{{'Source', [S 'Voltage~Source~(Three-Phase)'], {}, {'L1', 'ground', 'R1', 'abc'}}}; current_sensors(T, 'abc', 'l')
            {{'Load', [P 'Wye-Connected Load'], parameters, {'L1', 'l', 'R1', 'ground'}}}];
    case 'T2'
        source = {'vline_rms', '400', 'freq', '50', 'impedance_option', '4', 'R', '0.5', 'L', '2e-3', 'harmonic_option', '1', ...
            'harmonic_orders', '[5, 7]', 'harmonic_ratios', '[0.1, 0.05]'};
        parameters = [values, structure('component_structure', 'ParallelRC'), {'R', '20', 'C', '1e-4', 'R_parasitic', '0.1'}];
        blocks = [{{'Source', [S 'Voltage~Source~(Three-Phase)'], source, {'L1', 'ground', 'R1', 'abc'}}}; current_sensors(T, 'abc', 'l')
            {{'Load', [P 'Delta-Connected Load'], parameters, {'L1', 'l'}}; {'Reference', [C 'Delta Reference~(Three-Phase)'], {}, {'L1', 'l'}}}];
    case 'T3'
        parameters = [structure('component_structure', 'ParallelRL'), {'R', '5', 'L', '0.01'}];
        blocks = [{{'Source', [S 'Current~Source~(Three-Phase)'], {'iphase_rms', '10', 'freq', '50'}, {'L1', 'ground', 'R1', 'abc'}}
            {'RLC', [P 'RLC (Three-Phase)'], parameters, {'L1', 'abc', 'R1', 'n'}}
            {'Neutral', [C 'Grounded Neutral~(Three-Phase)'], {}, {'L1', 'n'}}}; voltage_sensors(T, 'abc', 1)];
    case 'T4'
        load = [structure('component_structure_PQ', 'ParallelRLC'), {'VRated', '400', 'FRated', '50', 'P', '3000', 'Qpos', '1000', 'Qneg', '-500', ...
            'Vmag0', '0'}];    % 블록 기본값은 24 kV 정상 상태의 축전기 전압에서 시작한다. 시험 모델은 0에서 시작한다.
        blocks = [{{'Magnitude', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant_unit', 'V', 'constant', '400'}, {'R1', 'vt'}}
            unit_sine('Angle', 'angle', 'rad', 0.5, 2, 0)
            {'Source', [S 'Controlled Voltage~Source~(Three-Phase)'], {'input_option', 'ee.enum.inputType.singleFreqAC', 'FRated', '50'}, ...
            {'L1', 'vt', 'L2', 'angle', 'L3', 'ground', 'R1', 'abc'}}}; current_sensors(T, 'abc', 'f')
            {{'Feeder', [P 'RLC (Three-Phase)'], {'R', '1'}, {'L1', 'f', 'R1', 'l'}}
            {'Load', [P 'Wye-Connected Load'], load, {'L1', 'l', 'R1', 'ground'}}}];
    case 'T5'
        blocks = [phase_signals('A', 10 * sqrt(2) * [1 1 1], 'i')
            {{'Source', [S 'Controlled Current~Source~(Three-Phase)'], {'G_parasitic', '1e-3'}, {'L1', 'i', 'L2', 'ground', 'R1', 'abc'}}
            {'Permute', [C 'Phase Permute'], {}, {'L1', 'abc', 'R1', 'abc2'}}
            {'Load', [P 'Wye-Connected Load'], [values, {'R', '2'}], {'L1', 'abc2', 'R1', 'ground'}}}; voltage_sensors(T, 'abc2', 1)];
    case 'T6'
        blocks = {{'Source', [S 'Voltage~Source~(Three-Phase)'], {'vline_rms', '400', 'freq', '50', 'impedance_option', '0'}, ...
            {'L1', 'ground', 'R1', 'abc'}}
            {'SplitterA', [C 'Phase Splitter'], {}, {'L1', 'abc', 'R1', 'pa', 'R2', 'pb', 'R3', 'pc'}}
            {'SplitterB', [C 'Phase Splitter'], {}, {'L1', 'p', 'R1', 'pa', 'R2', 'pb', 'R3', 'pc'}}
            {'Open', [C 'Open Circuit~(Three-Phase)'], {}, {'L1', 'p'}}};
        blocks = [blocks; current_sensors(T, 'p', 'r')
            {{'RLC', [P 'RLC (Three-Phase)'], {'R', '10'}, {'L1', 'r', 'R1', 'n'}}
            {'Neutral', [C 'Floating Neutral~(Three-Phase)'], {}, {'L1', 'n'}}}];
    case 'N1'
        blocks = [phase_signals('V', [100 60 30], 'v')
            {{'Source', [S 'Controlled Voltage~Source~(Three-Phase)'], {}, {'L1', 'v', 'L2', 'ground', 'R1', 'abc'}}}
            current_sensors(T, 'abc', 'l')
            {{'RLC', [P 'RLC (Three-Phase)'], [structure('component_structure', 'SeriesRL'), {'R', '10', 'L', '0.02'}], {'L1', 'l', 'R1', 'n'}}
            {'Neutral', [C 'Neutral Port~(Three-Phase)'], {}, {'L1', 'n', 'R1', 'neutral'}}
            T.resistor('Resistor', 'neutral', 'ground', 5); T.voltage_sensor('Voltage', 'neutral', 'y4')}];
end
end

% 묶음 from → 상마다 전류 센서 (출력 1~3) → 묶음 to.
function blocks = current_sensors(T, from, to)
splitter = 'ee_lib/Connectors &~References/Phase Splitter';
blocks = {{'SplitFrom', splitter, {}, {'L1', from, 'R1', 'fa', 'R2', 'fb', 'R3', 'fc'}}
    {'SplitTo', splitter, {}, {'L1', to, 'R1', 'ta', 'R2', 'tb', 'R3', 'tc'}}};
phases = 'abc';
for k = 1:3
    blocks{end + 1, 1} = T.current_sensor(['Current' phases(k)], ['f' phases(k)], ['t' phases(k)], sprintf('y%d', k)); %#ok<AGROW>
end
end

function blocks = voltage_sensors(T, bundle, first)
blocks = {{'SplitVoltage', 'ee_lib/Connectors &~References/Phase Splitter', {}, {'L1', bundle, 'R1', 'va', 'R2', 'vb', 'R3', 'vc'}}};
phases = 'abc';
for k = 1:3
    blocks{end + 1, 1} = T.voltage_sensor(['Voltage' phases(k)], ['v' phases(k)], sprintf('y%d', first + k - 1)); %#ok<AGROW>
end
end

% 50 Hz 사인 셋 (위상 0, −120°, +120°)을 묶은 벡터 신호.
function blocks = phase_signals(unit, amplitudes, node)
phases = 'abc';
offsets = [0, -2 * pi / 3, 2 * pi / 3];
blocks = {};
for k = 1:3
    blocks{end + 1, 1} = unit_sine(['Signal' phases(k)], ['s' phases(k)], unit, amplitudes(k), 50, offsets(k)); %#ok<AGROW>
end
concatenate = 'fl_lib/Physical Signals/Functions/PS Concatenate';
blocks = [blocks; {{'ConcatenateAB', concatenate, {'catColumns', 'true'}, {'L1', 'sa', 'L2', 'sb', 'R1', 'sab'}}
    {'ConcatenateABC', concatenate, {'catColumns', 'true'}, {'L1', 'sab', 'L2', 'sc', 'R1', node}}}];
end

function block = unit_sine(name, node, unit, amplitude, frequency_Hz, phase_rad, bias)
if nargin < 7
    bias = 0;
end
number = @(value) num2str(value, 17);
block = {name, 'fl_lib/Physical Signals/Sources/PS Sine Wave', {'amplitude_unit', unit, 'amplitude', number(amplitude), 'bias_unit', unit, ...
    'bias', number(bias), 'frequency_SI', number(frequency_Hz), 'frequency_SI_unit', 'Hz', 'phase', number(phase_rad), 'phase_unit', 'rad'}, ...
    {'R1', node}};
end

% ---------------------------------------------------------------------------------------------------------------
% 절대 기준점

function blocks = reference_blocks(name)
switch name
    case 'G1', folder = 'Gas'; tail = '(G)'; fluid = 'Gas Properties (G)'; sensor = 'Pressure & Temperature Sensor (G)'; second = 'K';
    case 'MA1', folder = 'Moist Air'; tail = '(MA)'; fluid = 'Moist Air Properties~(MA)'; sensor = 'Pressure &~Temperature Sensor~(MA)'; second = 'K';
    case 'P1', folder = 'Two-Phase Fluid'; tail = '(2P)'; fluid = 'Two-Phase Fluid~Properties (2P)'; sensor = 'Pressure,~Temperature &~Internal Energy~Sensor (2P)'; second = 'kJ/kg';
end
F = ['fl_lib/' folder '/'];
options = {'reference', 'foundation.enum.MeasurementReference.difference', 'temperature', 'true'};
if strcmp(name, 'P1')
    options = {'reference', 'foundation.enum.MeasurementReference.difference', 'internal_energy', 'true'};
end
if strcmp(name, 'P1')
    % 2상 저장조에는 압력 입력이 없다. 대기압 저장조와 압력 원천 (차이 입력)을 쓴다.
    supply = {unit_sine('Pressure', 'p', 'Pa', 5e4, 1, 0.3, 2e5 - 101325)
        {'Reservoir', [F 'Elements/Reservoir ' tail], {}, {'L1', 'r'}}
        {'Source', [F 'Sources/Pressure Source ' tail], {}, {'L1', 'r', 'L2', 'p', 'R1', 'tank'}}};
else
    supply = {unit_sine('Pressure', 'p', 'Pa', 5e4, 1, 0.3, 2e5)
        {'Reservoir', [F 'Elements/Reservoir ' tail], {'pressure_input', 'true'}, {'L1', 'tank', 'R1', 'p'}}};
end
blocks = [supply; {
    {'Sensor', [F 'Sensors/' sensor], options, {'L1', 'tank', 'R1', 'zero', 'R2', 'y1@Pa', 'R3', ['y2@' second]}}
    {'Zero', [F 'Elements/Absolute Reference~' tail], {}, {'L1', 'zero'}}
    {'Fluid', [F 'Utilities/' fluid], {}, {'R1', 'tank'}}}];
end

% ---------------------------------------------------------------------------------------------------------------
% 밸브 작동기

function blocks = actuator_blocks(T, name)
if strcmp(name(1:2), 'PA')
    amplitude = 8 + 6 * strcmp(name, 'PA2');
    % 물리 신호만으로는 회로가 없다. 전압 원천과 센서를 지나게 한다.
    blocks = {T.sine_signal('Command', 'c', amplitude, 0, 2, 0); T.voltage_source('Source', 'c', 'v'); T.voltage_sensor('Sensor', 'v', 'u')
        {'Gain', 'fl_lib/Physical Signals/Functions/PS Gain', {'gain', '1', 'gain_unit', '1/V'}, {'L1', 'u', 'R1', 'command'}}
        {'Actuator', 'SimscapeFluids_lib/Valve Actuators/Proportional Valve~Actuator', {}, {'L1', 'command', 'R1', 'y1@m'}}};
    return
end
F = 'fl_lib/Isothermal Liquid/';
options = {};
bias = 2e-3;
if strcmp(name, 'FF2')
    options = {'open_orientation', 'fluids.isothermal_liquid.valves_orifices.enum.spool_orientation.negative'};
    bias = -2e-3;
end
blocks = {unit_sine('Flow', 'm', 'kg/s', 0.4, 1, 0.3, 0.1); unit_sine('Position', 's', 'm', 2.5e-3, 1.7, 0.5, bias)
    {'Inlet', [F 'Elements/Reservoir (IL)'], {}, {'L1', 'tank'}}
    {'FlowSource', [F 'Sources/Flow Rate Source (IL)'], {'source_type', 'foundation.enum.constant_controlled.controlled'}, {'L1', 'tank', 'L2', 'm', 'R1', 'a'}}
    {'Force', 'SimscapeFluids_lib/Isothermal Liquid/Valves & Orifices/Valve Actuators &~Forces/Spool Orifice Flow~Force (IL)', options, ...
    {'L1', 'a', 'L2', 's', 'R1', 'b', 'R2', 'y1@N'}}
    {'Outlet', [F 'Elements/Reservoir (IL)'], {}, {'L1', 'b'}}
    {'Fluid', [F 'Utilities/Isothermal Liquid~Properties (IL)'], {}, {'R1', 'tank'}}};
end
