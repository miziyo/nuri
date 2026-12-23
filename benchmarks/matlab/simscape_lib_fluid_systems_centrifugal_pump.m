function model = simscape_lib_fluid_systems_centrifugal_pump(output_folder, name)
% 작업 503e (lib_fluid_systems): Centrifugal Pump (IL), (TL) 시험 모델 C1–C4를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_centrifugal_pump()          -> benchmarks/data/simscape_lib_fluid_systems_centrifugal_pump_*.csv
%       model = simscape_lib_fluid_systems_centrifugal_pump([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/centrifugal_pump_fixtures.jl과 같다.
%   축: 관성 0.05 kg*m^2 (마디 r, 정지에서 출발), 이상 토크 원천 u(t) = U_b + U_a sin(2πt) N*m (r을 민다), 회전 운동 센서.
%   IL (C1 해석, C2 1-D 표, C3 2-D 표): 물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0. 저장조 n0 → 유량 센서 → a → 펌프 (A = a, B = b),
%     b → 층류 누설 (d 6.3 mm, L 1 m) → n0. 펌프 R = r, C = 바닥. 곡선은 블록 기본값.
%   TL (C4 해석): 물 표 (섞인 공기 0.5 %), 저장조 n0 (면적 0.01) → 유량 센서 → a → 펌프 → b → 흐름 저항 (3.4e5 Pa, 0.65 kg/s,
%     면적 0.01) → 다른 저장조 n1. 펌프 포트 면적 0.01 m^2.
%   토크: C1, C4 (4, 2), C2 (6, 2), C3 (9, 2) N*m.
% 포트 (PC 탐침에서 확인): IL 펌프 LConn [B], RConn [R C A]. TL 펌프 LConn [A B], RConn [R C].
%   토크 원천은 힘 원천과 같은 꼴 LConn [구동 쪽], RConn [신호 S, 기준]이다 (R2026a에서 확인). 유량 센서 (TL)는
%   에너지 유량 출력이 기본으로 켜져 있어 끈다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 2, 101).
% 출력: ω [rad/s], θ [rad], ṁ (n0에서 a로) [kg/s], p_b [Pa], (TL) T_b [K].

names = {'C1', 'C2', 'C3', 'C4'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_centrifugal_pump_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
TR = 'fl_lib/Mechanical/Rotational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
MO = 'fl_lib/Mechanical/Mechanical Sources/';
switch name
    case 'C1'
        torque = [4 2];
        spec = 'nominal';
    case 'C2'
        torque = [6 2];
        spec = 'table1D';
    case 'C3'
        torque = [9 2];
        spec = 'table2D';
    otherwise
        torque = [4 2];
        spec = 'Nominal';
end
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2), 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
blocks = {
    {[MO 'Ideal Torque Source'], {}, {'r', 'g'}, {'L1', 'R2'}, {'u1'}, [], {}, {}}
    {[TR 'Inertia'], {'inertia', num(0.05), 'inertia_unit', 'kg*m^2'}, {'r'}, {'X1'}, {}, [], {}, {}}
    {[TR 'Mechanical Rotational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
    {[MS 'Ideal Rotational Motion Sensor'], {}, {'r', 'g'}, {'X1', 'X2'}, {}, [1 2], {'rad/s', 'rad'}, {}}
    };
if ~strcmp(name, 'C4')
    IL = 'fl_lib/Isothermal Liquid/';
    properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
        'air_fraction', '0'};
    pump = {'pump_parameterization', ['fluids.isothermal_liquid.pumps_motors.enum.centrifugal_pump_spec.' spec]};
    blocks = [blocks; {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {}, 3, {'kg/s'}, {}}
        {'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Centrifugal Pump (IL)', pump, {'a', 'b', 'r', 'g'}, ...
            {'R3', 'L1', 'R1', 'R2'}, {}, [], {}, {}}
        {[IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(6.3e-3), 'diameter_unit', 'm', 'length', num(1), ...
            'length_unit', 'm'}, {'b', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'b'}, ...
            {'L1'}, {}, 4, {'Pa'}, {}}
        }];
else
    TL = 'fl_lib/Thermal Liquid/';
    pump = {'pump_parameterization', ['fluids.thermal_liquid.pumps_motors.enum.CentrifugalPumpParameterization.' spec], ...
        'area', num(0.01), 'area_unit', 'm^2'};
    resistance = {'delta_p_nominal', num(3.4e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.65), ...
        'area', num(0.01)};
    blocks = [blocks; {
        {[TL 'Utilities/Thermal Liquid Settings (TL)'], water_settings(0.005), {'n0'}, {'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], {'area', num(0.01)}, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], {'area', num(0.01)}, {'n1'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sensors/Flow Rate Sensor (TL)'], {'energy_flow_measure', 'false'}, {'n0', 'a'}, {'L1', 'R1'}, {}, 3, {'kg/s'}, {}}
        {'SimscapeFluids_lib/Thermal Liquid/Pumps & Motors/Centrifugal Pump (TL)', pump, {'a', 'b', 'r', 'g'}, ...
            {'L1', 'L2', 'R1', 'R2'}, {}, [], {}, {}}
        {[TL 'Elements/Flow Resistance (TL)'], resistance, {'b', 'n1'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[TL 'Sensors/Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'b'}, {'L1'}, {}, [4 5], ...
            {'Pa', 'K'}, {}}
        }];
end

model = ['lib_fluid_systems_centrifugal_pump_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(torque(2)), 'bias', num(torque(1)), ...
    'amplitude_unit', 'N*m', 'bias_unit', 'N*m', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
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
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '2', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 2, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function params = water_settings(air_fraction)
% 기본 물 물성표 (행: 온도, 열: 압력). thermal_liquid_basic_models.m의 water_fluid()와 같다.
data = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'thermal_liquid_water_iapws.csv'));
T = unique(data(:, 1))';
p = unique(data(:, 2))';
shape = @(column) reshape(data(:, column), numel(p), numel(T))';
m = @(value) mat2str(value, 17);
params = {'T_TLU', m(T), 'T_TLU_unit', 'K', 'p_TLU', m(p), 'p_TLU_unit', 'Pa', ...
    'T_min', m(T(1)), 'T_min_unit', 'K', 'T_max', m(T(end)), 'T_max_unit', 'K', ...
    'p_min', m(p(1)), 'p_min_unit', 'Pa', 'p_max', m(p(end)), 'p_max_unit', 'Pa', ...
    'T_atm', m(293.15), 'T_atm_unit', 'K', 'p_atm', m(101325), 'p_atm_unit', 'Pa', ...
    'rho_TLU', m(shape(3)), 'rho_TLU_unit', 'kg/m^3', 'beta_TLU', m(shape(4)), 'beta_TLU_unit', 'Pa', ...
    'alpha_TLU', m(shape(5)), 'alpha_TLU_unit', '1/K', 'u_TLU', m(shape(6)), 'u_TLU_unit', 'J/kg', ...
    'cp_TLU', m(shape(7)), 'cp_TLU_unit', 'J/(kg*K)', 'nu_TLU', m(shape(8)), 'nu_TLU_unit', 'm^2/s', ...
    'k_TLU', m(shape(9)), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', m(air_fraction), ...
    'R_air', m(287), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', 'false', 'p_crit', m(3e6), 'p_crit_unit', 'Pa'};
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
