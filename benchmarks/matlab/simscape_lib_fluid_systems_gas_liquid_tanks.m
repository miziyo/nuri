function model = simscape_lib_fluid_systems_gas_liquid_tanks(output_folder, name)
% 작업 504c (lib_fluid_systems): Tank (G-IL), Tank (G-TL) 시험 모델 GL1, GL2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_gas_liquid_tanks()          -> benchmarks/data/simscape_lib_fluid_systems_gas_liquid_tanks_<GL1|GL2>.csv
%       model = simscape_lib_fluid_systems_gas_liquid_tanks([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/gas_liquid_tanks_fixtures.jl의 GL1, GL2와 같다.
% 기체 물성은 Gas Properties (G)로 Nuri 기본 완전 기체 (R 287, c_p 1000, h_ref 420e3 at 293.15 K)와 Mach_rev 1e-9를 준다.
% GL1 액체는 Isothermal Liquid Properties (IL) (870 kg/m^3, 1.5e9 Pa, 2e-5 m^2/s, 공기 0), GL2는 기본 물 표다.
% 탱크 블록 경로는 SimscapeFluids_lib에서 이름으로 찾는다.
% 추정 (PC에서 확인 필요): 탱크 포트 순서 (액체 LConn [A2 B2 V L], 기체·열 RConn [A1 B1 H1 (H2)]),
%   매개변수 이름 (volume_total, area_A1B1, inlet_heights_A2B2, inlet_areas_A2B2), 시작값 변수 이름.
% 매개변수 이름이 틀리면 대화 상자 매개변수 이름 목록을, 포트 수가 다르면 LConn, RConn 수를 오류 문구에 넣고 멈춘다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: GL1 (V, L, p, T_G, 출구 mdot), GL2 (V, L, p, T_G, T_L, 출구 mdot).

names = {'GL1', 'GL2'};
if nargin >= 2 && ~isempty(name)
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for n = 1:numel(names)
    model = build_model(names{n});
    out = sim(model, 'TimeOut', 900);
    if numel(out.tout) ~= 101
        error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    header = cell(1, size(data, 2));
    header{1} = 't_s';
    for k = 2:size(data, 2)
        header{k} = sprintf('y%d', k - 1);
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_gas_liquid_tanks_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
GE = 'fl_lib/Gas/Elements/';
GN = 'fl_lib/Gas/Sensors/';
GU = 'fl_lib/Gas/Utilities/';
IL = 'fl_lib/Isothermal Liquid/';
TL = 'fl_lib/Thermal Liquid/';
TH = 'fl_lib/Thermal/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
gas = {'gas_spec', 'foundation.enum.gas_spec.perfect_gas', 'R', num(287), 'R_unit', 'J/(kg*K)', 'Z', num(1), ...
    'T_ref', num(293.15), 'T_ref_unit', 'K', 'h_ref', num(420e3), 'h_ref_unit', 'J/kg', 'cp_ref', num(1000), ...
    'cp_ref_unit', 'J/(kg*K)', 'mu_ref', num(18e-6), 'mu_ref_unit', 'Pa*s', 'k_ref', num(0.026), 'k_ref_unit', 'W/(m*K)', ...
    'T_atm', num(293.15), 'T_atm_unit', 'K', 'p_atm', num(101325), 'p_atm_unit', 'Pa', 'Mach_rev', num(1e-9)};
% 기체 입구 저장조 3.5e5 Pa, 320 K, 출구 대기압 300 K, 포트 1e-3 m^2. 두 저항 1e5 Pa at 0.02 kg/s, 포트 1e-3 m^2.
gas_inlet = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(3.5e5), ...
    'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(320), 'reservoir_temperature_unit', 'K', ...
    'area_A', num(1e-3), 'area_A_unit', 'm^2'};
gas_outlet = {'reservoir_temperature', num(300), 'reservoir_temperature_unit', 'K', 'area_A', num(1e-3), 'area_A_unit', 'm^2'};
gas_resistance = {'delta_p_nominal', num(1e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.02), ...
    'mdot_nominal_unit', 'kg/s', 'area', num(1e-3), 'area_unit', 'm^2'};
% 탱크: V_T 2e-2 m^3, 단면적 0.05 m^2, 기체 입구 면적 1e-3 m^2, 액체 입구 A2 (0.05 m), B2 (0 m), 면적 1e-3 m^2.
% 시작: 액체 1e-2 m^3, 기체 2e5 Pa, 300 K, 액체 (GL2) 300 K.
tank = {'num_inlet', '2', 'volume_total', num(2e-2), 'volume_total_unit', 'm^3', 'volume_spec', '1', ...
    'tank_area', num(0.05), 'tank_area_unit', 'm^2', 'area_A1B1', vec([1e-3 1e-3]), 'area_A1B1_unit', 'm^2', ...
    'inlet_heights_A2B2', vec([0.05 0]), 'inlet_heights_A2B2_unit', 'm', 'inlet_areas_A2B2', vec([1e-3 1e-3]), ...
    'inlet_areas_A2B2_unit', 'm^2', 'g', num(9.81), 'level_check', 'simscape.enum.assert.action.none'};
initial = {{{'p_I', 'p_G_I', 'p_G', 'p'}, 2e5, 'Pa'}, {{'T_I', 'T_G_I', 'T_G', 'T'}, 300, 'K'}, ...
    {{'volume', 'V_L_I', 'V_liquid', 'V_L'}, 1e-2, 'm^3'}};
gas_wall = {'area', num(0.5), 'area_unit', 'm^2', 'heat_tr_coeff', num(20), 'heat_tr_coeff_unit', 'W/(m^2*K)'};
liquid_wall = {'area', num(0.5), 'area_unit', 'm^2', 'heat_tr_coeff', num(200), 'heat_tr_coeff_unit', 'W/(m^2*K)'};

% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택, 입력 원천 이름, 출력 번호, 출력 단위, 시작값}
% 보존 포트를 뺀 나머지 핸들을 [LConn RConn] 순으로 입력에, 그다음 출력에 쓴다.
% 기체 저장조 LConn1 A, 기체 저항 LConn1 A, RConn1 B, 기체 압력·온도 센서 LConn1 A, RConn1 P (500c).
blocks = {
    {[GU 'Gas Properties (G)'], gas, {'g0'}, {'R1'}, {}, [], {}, {}}
    {[GE 'Reservoir (G)'], gas_inlet, {'g0'}, {'L1'}, {}, [], {}, {}}
    {[GE 'Flow Resistance (G)'], gas_resistance, {'g0', 'ga'}, {'L1', 'R1'}, {}, [], {}, {}}
    };
if strcmp(name, 'GL1')
    tank_path = find_tank('Tank (G-IL)');
    blocks{end + 1} = {tank_path, tank, {'la', 'lb', 'ga', 'gb', 'h1'}, {'L1', 'L2', 'R1', 'R2', 'R3'}, {}, [1, 2], ...
        {'m^3', 'm'}, initial};
else
    tank_path = find_tank('Tank (G-TL)');
    tl_initial = [initial, {{{'T_L_I', 'T_liquid', 'T_L'}, 300, 'K'}}];
    blocks{end + 1} = {tank_path, tank, {'la', 'lb', 'ga', 'gb', 'h1', 'h2'}, {'L1', 'L2', 'R1', 'R2', 'R3', 'R4'}, {}, ...
        [1, 2], {'m^3', 'm'}, tl_initial};
end
blocks = [blocks; {
    {[GN 'Pressure & Temperature Sensor (G)'], {}, {'ga'}, {'L1'}, {}, 3, {'Pa'}, {}}
    {[TH 'Thermal Elements/Thermal Reference'], {}, {'tg'}, {'L1'}, {}, [], {}, {}}
    {[TH 'Thermal Sensors/Temperature Sensor'], {}, {'h1', 'tg'}, {'L1', 'R1'}, {}, 4, {'K'}, {}}
    {[GE 'Flow Resistance (G)'], gas_resistance, {'gb', 'gout'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[GE 'Reservoir (G)'], gas_outlet, {'gout'}, {'L1'}, {}, [], {}, {}}
    {[TH 'Thermal Elements/Convective Heat Transfer'], gas_wall, {'h1', 'amb'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[TH 'Thermal Sources/Temperature Source'], {'temperature', num(280)}, {'amb'}, {'L1'}, {}, [], {}, {}}
    }];
% 액체 쪽. 유량 원천 LConn [A M], RConn [B]. 유량 센서 LConn1 A, RConn1 B, RConn2 M (TL은 에너지 유량 끔).
if strcmp(name, 'GL1')
    properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
        'air_fraction', '0'};
    leakage = {'diameter', num(5e-3), 'diameter_unit', 'm', 'length', num(0.5), 'length_unit', 'm'};
    blocks = [blocks; {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'l0'}, {'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], {}, {'l0'}, {'L1'}, {}, [], {}, {}}
        {[IL 'Sources/Flow Rate Source (IL)'], {}, {'l0', 'la'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
        {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'lb', 'lc'}, {'L1', 'R1'}, {}, 5, {'kg/s'}, {}}
        {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'lc', 'lr'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], {}, {'lr'}, {'L1'}, {}, [], {}, {}}
        }];
    output = 5;
    root = 'l0';
else
    inlet = {'reservoir_temperature', num(330), 'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2'};
    outlet = {'reservoir_temperature', num(300), 'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2'};
    resistance = {'delta_p_nominal', num(1e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.5), 'area', num(1e-3)};
    blocks = [blocks; {
        {[TL 'Utilities/Thermal Liquid Settings (TL)'], water_settings(), {'l0'}, {'R1'}, {}, [], {}, {}}
        {[TH 'Thermal Sensors/Temperature Sensor'], {}, {'h2', 'tg'}, {'L1', 'R1'}, {}, 5, {'K'}, {}}
        {[TH 'Thermal Elements/Convective Heat Transfer'], liquid_wall, {'h2', 'amb'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], inlet, {'l0'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sources/Flow Rate Source (TL)'], {'power_spec', 'foundation.enum.power_spec.none'}, {'l0', 'la'}, ...
            {'L1', 'R1'}, {'u1'}, [], {}, {}}
        {[TL 'Sensors/Flow Rate Sensor (TL)'], {'energy_flow_measure', 'false'}, {'lb', 'lc'}, {'L1', 'R1'}, {}, 6, ...
            {'kg/s'}, {}}
        {[TL 'Elements/Flow Resistance (TL)'], resistance, {'lc', 'lr'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], outlet, {'lr'}, {'L1'}, {}, [], {}, {}}
        }];
    output = 6;
    root = 'l0';
end

model = ['lib_fluid_systems_gas_liquid_tanks_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
% 기체와 액체는 따로 된 회로망이 아니라 탱크로 이어진 한 회로망이다. 풀이기 설정은 하나다.
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
% 액체 유입 질량 유량: 0.5 sin(2πt) + 1 [kg/s].
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.5), 'bias', num(1), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:output
    add_block('simulink/Sinks/Out1', sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block);
    set_parameters(block, item{2});
    if ~isempty(item{8})
        set_initials(block, item{8});
    end
    ports = get_param(block, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    conserving = zeros(1, numel(item{4}));
    for j = 1:numel(item{4})
        conserving(j) = select_port(block, ports, item{4}{j});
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
add_line(model, solver.RConn(1), nodes(root), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function tank_path = find_tank(block_name)
% SimscapeFluids_lib 안에서 이름이 같은 블록을 찾는다.
found = find_system('SimscapeFluids_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', block_name);
if isempty(found)
    error('SimscapeFluids_lib에 %s가 없다.', block_name);
end
tank_path = found{1};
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

function handle = select_port(block, ports, selector)
% 'L2'는 LConn(2), 'R3'은 RConn(3)이다.
index = str2double(selector(2:end));
if selector(1) == 'L'
    group = ports.LConn;
else
    group = ports.RConn;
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

function nodes = connect_node(model, nodes, key, handle)
if isKey(nodes, key)
    add_line(model, nodes(key), handle, 'autorouting', 'on');
else
    nodes(key) = handle;
end
end

function params = water_settings()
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
    'k_TLU', m(shape(9)), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', m(0.005), ...
    'R_air', m(287), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', 'false', 'p_crit', m(3e6), 'p_crit_unit', 'Pa'};
end

function add_output(model, handle, index, unit)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', unit);
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
