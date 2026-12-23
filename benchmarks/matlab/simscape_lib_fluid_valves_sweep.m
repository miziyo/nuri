function result = simscape_lib_fluid_valves_sweep(output_folder, selected, tolerance_factor)
% 작업 175 (정확도 감사 6차 ②): 밸브·오리피스 블록을 하나씩 압력원 사이에 놓고 유량을 기록한다.
% 사용법은 simscape_lib_driveline_vehicles.m과 같다.
%
% 사례 목록은 benchmarks/compare/valve_sweep_cases.json이다 (Nuri 쪽 simscape_valve_sweep.jl도 같은 파일을 읽는다).
%   pressures: 포트마다 압력 사인 [진폭, 치우침 [Pa], 주파수 [Hz], 위상 [rad]]. 유압은 계기압, 나머지는 절대 압력이다.
%              handle이 빈 줄은 Nuri에만 있는 포트다. as_signal이면 물리 신호로 준다.
%   signals:   위치·각·명령 신호 사인. positions: 블록이 내는 위치 출력.
%   parameters: 블록 매개변수. 값이 '~이름'이면 지금 값과 같은 열거형의 다른 항목이다.
% 출력: 포트마다 블록으로 들어가는 유량 (유압 m^3/s, 나머지 kg/s, outputs 순서), 그 뒤에 위치 [m].
%
% 압력원: IL, G, MA, TL은 압력 입력이 있는 저장조, 2P는 대기압 저장조와 압력 원천, H는 유압 압력 원천이다.

T = simscape_record_tools();
prefix = 'simscape_lib_fluid_valves_sweep_';
specification = fullfile(fileparts(mfilename('fullpath')), '..', 'compare', 'valve_sweep_cases.json');
cases = jsondecode(fileread(specification));
if ~iscell(cases)
    cases = num2cell(cases);
end
names = cellfun(@(item) item.name, cases, 'UniformOutput', false)';
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(name) build_case(cases{strcmp(names, name)});
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(item)
load_system('SimscapeFluids_lib');
load_system('sh_lib');
outputs = cellstr(item.outputs);
blocks = {};
ports = {};
pressures = item.pressures;
for k = 1:numel(pressures)
    port = pressures(k);
    if isempty(port.handle)
        continue
    end
    signal = ['p' port.port];
    blocks{end + 1, 1} = sine(['Pressure' port.port], signal, 'Pa', port.wave); %#ok<AGROW>
    if port.as_signal
        ports = [ports, {port.handle, signal}]; %#ok<AGROW>
        continue
    end
    number = find(strcmp(outputs, port.port));
    blocks = [blocks; pressure_port(item.domain, port.port, signal, number, isempty(ports))]; %#ok<AGROW>
    ports = [ports, {port.handle, ['v' port.port]}]; %#ok<AGROW>
end
signals = item.signals;
for k = 1:numel(signals)
    blocks{end + 1, 1} = sine(sprintf('Signal%d', k), sprintf('s%d', k), signals(k).unit, signals(k).wave); %#ok<AGROW>
    ports = [ports, {signals(k).handle, sprintf('s%d', k)}]; %#ok<AGROW>
end
positions = item.positions;
for k = 1:numel(positions)
    ports = [ports, {positions(k).handle, sprintf('y%d@%s', numel(outputs) + k, positions(k).unit)}]; %#ok<AGROW>
end
blocks = [blocks; {{'Valve', item.block, enumeration_values(item), ports}}; ground_blocks(item.domain)];
case_data = struct('blocks', {blocks}, 'stop_s', 1, 'steps', 400);
if strcmp(item.domain, 'P2')
    % 2상 물성 표에서는 상대 1e-10이면 풀이기가 첫 걸음에서 멈춘다. 1e-8로 둔다.
    case_data.options = {'RelTol', '1e-8', 'AbsTol', '1e-8'};
end
end

% '~이름' 값을 블록의 지금 열거형에 맞춘 전체 이름으로 바꾼다.
function parameters = enumeration_values(item)
parameters = {};
if isempty(item.parameters)
    return
end
parameters = cellstr(item.parameters)';
for k = 2:2:numel(parameters)
    if parameters{k}(1) == '~'
        current = get_param(strrep(item.block, '~', newline), parameters{k - 1});
        parameters{k} = [current(1:find(current == '.', 1, 'last')) parameters{k}(2:end)];
    end
end
end

% first이면 원천 마디 이름이 'tank'다. 풀이기 설정과 유체 물성이 그 마디에 붙는다 (유압은 기준 마디에 붙는다).
function blocks = pressure_port(domain, port, signal, number, first)
output = '';
if ~isempty(number)
    output = sprintf('y%d', number);
end
source = ['n' port];
if first && ~strcmp(domain, 'H')
    source = 'tank';
end
F = 'fl_lib/';
switch domain
    case 'H'
        blocks = {{['Source' port], [F 'Hydraulic/Hydraulic Sources/Hydraulic Pressure~Source'], {}, {'L1', source, 'R1', signal, 'R2', 'tank'}}
            {['Sensor' port], [F 'Hydraulic/Hydraulic Sensors/Hydraulic Flow Rate~Sensor'], {}, flow_ports(source, port, 'R1', 'R2', output, '@m^3/s')}};
        return
    case 'IL', folder = 'Isothermal Liquid'; tail = '(IL)';
    case 'G', folder = 'Gas'; tail = '(G)';
    case 'MA', folder = 'Moist Air'; tail = '(MA)';
    case 'TL', folder = 'Thermal Liquid'; tail = '(TL)';
    case 'P2', folder = 'Two-Phase Fluid'; tail = '(2P)';
end
if strcmp(domain, 'P2')
    % 압력 원천은 저장조와의 차이를 받는다. 대기압을 뺀 신호를 만든다.
    blocks = {{['Offset' port], 'fl_lib/Physical Signals/Sources/PS Constant', {'constant_unit', 'Pa', 'constant', '101325'}, {'R1', ['o' port]}}
        {['Minus' port], 'fl_lib/Physical Signals/Functions/PS Subtract', {}, {'L1', signal, 'L2', ['o' port], 'R1', ['d' port]}}
        {['Reservoir' port], [F folder '/Elements/Reservoir ' tail], {}, {'L1', ['r' port]}}
        {['Source' port], [F folder '/Sources/Pressure Source ' tail], {}, {'L1', ['r' port], 'L2', ['d' port], 'R1', source}}};
else
    blocks = {{['Reservoir' port], [F folder '/Elements/Reservoir ' tail], {'pressure_input', 'true'}, {'L1', source, 'R1', signal}}};
end
separator = '~';
options = {'energy_flow_measure', 'false'};
if strcmp(domain, 'G')
    separator = ' ';
elseif strcmp(domain, 'IL')
    options = {};
end
blocks{end + 1, 1} = {['Sensor' port], [F folder '/Sensors/Flow Rate Sensor' separator tail], options, flow_ports(source, port, 'R2', 'R1', output, '@kg/s')};
end

function ports = flow_ports(source, port, signal_handle, port_handle, output, unit)
ports = {'L1', source, port_handle, ['v' port]};
if ~isempty(output)
    ports = [ports, {signal_handle, [output unit]}];
end
end

% 유체 물성. 블록 기본값이고, 유압만 우리 기본 유체의 값을 준다.
function blocks = ground_blocks(domain)
F = 'fl_lib/';
if strcmp(domain, 'H')
    blocks = {{'Tank', [F 'Hydraulic/Hydraulic Elements/Hydraulic Reference'], {}, {'L1', 'tank'}}
        {'Fluid', [F 'Hydraulic/Hydraulic Utilities/Custom Hydraulic~Fluid'], {'density', '961.8732', 'viscosity_kin', '7.128305e-6'}, {'R1', 'tank'}}};
    return
end
properties = struct('IL', 'Isothermal Liquid/Utilities/Isothermal Liquid~Properties (IL)', 'G', 'Gas/Utilities/Gas Properties (G)', ...
    'MA', 'Moist Air/Utilities/Moist Air Properties~(MA)', 'TL', 'Thermal Liquid/Utilities/Thermal Liquid~Settings (TL)', ...
    'P2', 'Two-Phase Fluid/Utilities/Two-Phase Fluid~Properties (2P)').(domain);
blocks = {{'Fluid', [F properties], {}, {'R1', 'tank'}}};
end

function block = sine(name, node, unit, wave)
number = @(value) num2str(value, 17);
block = {name, 'fl_lib/Physical Signals/Sources/PS Sine Wave', {'amplitude_unit', unit, 'amplitude', number(wave(1)), 'bias_unit', unit, ...
    'bias', number(wave(2)), 'frequency_SI', number(wave(3)), 'frequency_SI_unit', 'Hz', 'phase', number(wave(4)), 'phase_unit', 'rad'}, {'R1', node}};
end
