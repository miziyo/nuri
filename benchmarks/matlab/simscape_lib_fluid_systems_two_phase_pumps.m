function model = simscape_lib_fluid_systems_two_phase_pumps(output_folder, name)
% 작업 510 (lib_fluid_systems): Fixed-Displacement Pump (2P), Variable-Displacement Pump (2P), Centrifugal Pump (2P)
% 시험 모델 Q1, Q2, Q3를
% Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_two_phase_pumps()          -> benchmarks/data/simscape_lib_fluid_systems_two_phase_pumps_*.csv
%       model = simscape_lib_fluid_systems_two_phase_pumps([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/two_phase_pumps_fixtures.jl과 같다.
%   물성: two_phase_basic_models('P1')의 Two-Phase Fluid Properties (2P) (물). 저장조 n0 (1 MPa, 300 K, 면적 0.01)
%   -> 유량 센서 -> a -> 펌프 (A = a, B = b) -> b -> 국부 조임 (고정 면적 2e-5, 포트 면적 0.01) -> 저장조 out (1 MPa, 300 K).
%   b에 체적실 (1e-4 m^3, 포트 1개, 면적 0.01, 시작 1 MPa, 300 K). 펌프 매개변수는 블록 기본값 (포트 면적 0.01).
%   축: 각속도 원천 ω(t) = 150 + 60 sin(2πt) rad/s (s와 바닥 사이), 토크 센서 s -> r, 펌프 R = r, C = 바닥.
%   Q2 용량 입력 D(t) = 4e-6 + 2e-6 sin(4πt) m^3/rad. Q3 (원심 펌프, 기본 해석 곡선)는 ω(t) = 185 + 60 sin(2πt) rad/s,
%   조임 면적 1e-4 m^2다.
% 포트 (R2026a에서 확인): 펌프는 IL 펌프처럼 LConn [(D) B], RConn [R C A]다. 각속도 원천과 토크 센서는
%   각각 LConn [R], RConn [신호 C]와 LConn [R], RConn [C 신호]다. 블록 경로는 라이브러리에서 이름으로 찾는다. 틀리면 오류 문구에 포트 수가 남는다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: ṁ [kg/s], Φ [W] (n0 -> a), τ [N*m] (s -> r), p_a [Pa], u_a [J/kg], p_b [Pa], T_b [K], u_b [J/kg].

names = {'Q1', 'Q2', 'Q3'};
if nargin >= 2 && ~isempty(name)
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for n = 1:numel(names)
    model = build_model(names{n});
    out = sim(model, 'TimeOut', 600);
    if numel(out.tout) ~= 101
        error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    header = cell(1, size(data, 2));
    header{1} = 't_s';
    for k = 2:size(data, 2)
        header{k} = sprintf('y%d', k - 1);
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_two_phase_pumps_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
MO = 'fl_lib/Mechanical/Mechanical Sources/';
TR = 'fl_lib/Mechanical/Rotational Elements/';
E = 'fl_lib/Two-Phase Fluid/Elements/';
N = 'fl_lib/Two-Phase Fluid/Sensors/';
area = @(key) {key, num(0.01), [key '_unit'], 'm^2'};
reservoir = [{'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Specified', 'pressure_atmospheric', 'false', ...
    'reservoir_pressure', num(1e6), 'reservoir_pressure_unit', 'Pa', ...
    'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.Temperature', 'reservoir_temperature', num(300), ...
    'reservoir_temperature_unit', 'K'}, area('area_A')];
properties = two_phase_basic_models('P1');
speed_bias = 150;
restriction_area = 2e-5;
top_port = 'L1';
if strcmp(name, 'Q1')
    pump_name = 'Fixed-Displacement Pump (2P)';
    pump_inputs = {};
elseif strcmp(name, 'Q3')
    pump_name = 'Centrifugal Pump (2P)';
    pump_inputs = {};
    speed_bias = 185;
    restriction_area = 1e-4;
else
    pump_name = 'Variable-Displacement Pump (2P)';
    pump_inputs = {'u2'};
    top_port = 'L2';
end
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택, 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
blocks = {
    {[MO 'Ideal Angular Velocity Source'], {}, {'s', 'g'}, {'L1', 'R2'}, {'u1'}, [], {}, {}}
    {[TR 'Mechanical Rotational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
    {[MS 'Ideal Torque Sensor'], {}, {'s', 'r'}, {'L1', 'R1'}, {}, 3, {'N*m'}, {}}
    {'fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)', properties.blocks{1}.params, {'n0'}, {'R1'}, {}, ...
        [], {}, {}}
    {[E 'Reservoir (2P)'], reservoir, {'n0'}, {'L1'}, {}, [], {}, {}}
    {[N 'Flow Rate Sensor (2P)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {}, [1 2], {'kg/s', 'W'}, {}}
    {library_block(pump_name), area('area'), {'a', 'b', 'r', 'g'}, {'R3', top_port, 'R1', 'R2'}, pump_inputs, [], {}, {}}
    {[N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'internal_energy', 'true'}, {'a'}, {'L1'}, {}, [4 5], ...
        {'Pa', 'J/kg'}, {}}
    {[E 'Constant Volume Chamber (2P)'], [{'num_ports', 'foundation.enum.num_ports.one', 'volume', num(1e-4), ...
        'volume_unit', 'm^3', 'p_init', num(1e6), 'p_init_unit', 'Pa', 'energy_spec', 'foundation.enum.energy_spec.temperature', ...
        'T_init', num(300), 'T_init_unit', 'K'}, area('area_A')], {'b', 'h'}, {'L1', 'L2'}, {}, [], {}, {}}
    {[E 'Local Restriction (2P)'], [{'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', ...
        num(restriction_area), 'restriction_area_unit', 'm^2'}, area('area')], {'b', 'out'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[E 'Reservoir (2P)'], reservoir, {'out'}, {'L1'}, {}, [], {}, {}}
    {[N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, ...
        {'b'}, {'L1'}, {}, [6 7 8], {'Pa', 'K', 'J/kg'}, {}}
    };

model = ['lib_fluid_systems_two_phase_pumps_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(60), 'bias', num(speed_bias), ...
    'amplitude_unit', 'rad/s', 'bias_unit', 'rad/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(2e-6), 'bias', num(4e-6), ...
    'amplitude_unit', 'm^3/rad', 'bias_unit', 'm^3/rad', 'frequency_SI', '2', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:numel(blocks)
    item = blocks{k};
    block_path = sprintf('%s/b%d', model, k);
    add_block(item{1}, block_path);
    set_parameters(block_path, item{2});
    if ~isempty(item{8})
        set_initials(block_path, item{8});
    end
    ports = get_param(block_path, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    conserving = zeros(1, numel(item{4}));
    for j = 1:numel(item{4})
        conserving(j) = select_port(block_path, ports, item{4}{j});
    end
    signals = setdiff(handles, conserving, 'stable');
    if numel(signals) ~= numel(item{5}) + numel(item{6})
        error('%s: 신호 포트가 %d개다. 입력 %d개, 출력 %d개를 예상했다 (LConn %d, RConn %d).', item{1}, numel(signals), ...
            numel(item{5}), numel(item{6}), numel(ports.LConn), numel(ports.RConn));
    end
    for j = 1:numel(item{3})
        nodes = connect_node(model, nodes, item{3}{j}, conserving(j));
    end
    for j = 1:numel(item{5})
        source_ports = get_param([model '/' item{5}{j}], 'PortHandles');
        add_line(model, source_ports.RConn(1), signals(j), 'autorouting', 'on');
    end
    signals = signals(numel(item{5}) + 1:end);
    for j = 1:numel(item{6})
        add_output(model, signals(j), item{6}(j), item{7}{j});
    end
end
if ~strcmp(name, 'Q2')
    % Q1, Q3은 용량 입력을 쓰지 않는다.
    delete_block([model '/u2']);
end
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function path = library_block(block_name)
% Simscape Fluids 라이브러리에서 이름이 같은 블록의 경로를 찾는다.
load_system('SimscapeFluids_lib');
found = find_system('SimscapeFluids_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', block_name);
if isempty(found)
    error('SimscapeFluids_lib에 %s 블록이 없다.', block_name);
end
path = found{1};
end

function handle = select_port(block, ports, selector)
% 'L2'는 LConn(2), 'R3'은 RConn(3), 'X1'은 [LConn RConn](1)이다.
index = str2double(selector(2:end));
if selector(1) == 'L'
    group = ports.LConn;
elseif selector(1) == 'R'
    group = ports.RConn;
else
    group = [ports.LConn ports.RConn];
end
if index > numel(group)
    error('%s: 포트 %s가 없다 (LConn %d, RConn %d).', get_param(block, 'ReferenceBlock'), selector, ...
        numel(ports.LConn), numel(ports.RConn));
end
handle = group(index);
end

function set_parameters(block, params)
% 매개변수를 하나씩 준다. 실패하면 블록의 대화 상자 매개변수 이름을 오류 문구에 넣는다.
for k = 1:2:numel(params)
    try
        set_param(block, params{k}, params{k + 1});
    catch failure
        names = fieldnames(get_param(block, 'DialogParameters'));
        error('%s: %s = %s 실패 (%s). 매개변수 이름: %s', get_param(block, 'ReferenceBlock'), params{k}, ...
            params{k + 1}, failure.message, strjoin(names', ', '));
    end
end
end

function set_initials(block, targets)
% 시작값 목표마다 후보 변수 이름을 차례로 시도해 High로 둔다. 나머지 시작값 변수는 None으로 내린다.
names = fieldnames(get_param(block, 'DialogParameters'));
chosen = {};
for t = 1:numel(targets)
    candidates = targets{t}{1};
    found = '';
    for k = 1:numel(candidates)
        if any(strcmp(names, [candidates{k} '_specify']))
            found = candidates{k};
            break
        end
    end
    if isempty(found)
        specify = names(endsWith(names, '_specify'));
        error('%s: 시작값 변수 후보 %s가 없다. _specify 매개변수: %s', get_param(block, 'ReferenceBlock'), ...
            strjoin(candidates, ', '), strjoin(specify', ', '));
    end
    set_param(block, [found '_specify'], 'on', [found '_priority'], 'High', found, num2str(targets{t}{2}, 17), ...
        [found '_unit'], targets{t}{3});
    chosen{end + 1} = found; %#ok<AGROW>
end
others = erase(names(endsWith(names, '_priority')), '_priority');
for other = setdiff(others, chosen)'
    set_param(block, [other{1} '_specify'], 'on', [other{1} '_priority'], 'None');
end
end

function nodes = connect_node(model, nodes, key, handle)
if isKey(nodes, key)
    add_line(model, nodes(key), handle, 'autorouting', 'on');
else
    nodes(key) = handle;
end
end

function add_output(model, handle, index, unit)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', unit);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
