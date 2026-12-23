function model = simscape_lib_fluid_systems_jet_pump(output_folder, name)
% 작업 503h (lib_fluid_systems): Jet Pump (IL) 시험 모델 J1–J3과 Jet Pump (TL) 시험 모델 J4를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_jet_pump()          -> benchmarks/data/simscape_lib_fluid_systems_jet_pump_*.csv
%       model = simscape_lib_fluid_systems_jet_pump([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/jet_pump_fixtures.jl과 같다.
%   물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0. 대기 저장조 n0. 압력 원천 (n0 → na, p_na − p_n0 = u(t)), u = 2e6 − 101325 + 1e6 sin(2πt) Pa.
%   na → 유량 센서 → a → 펌프 A. 대기 저장조 ns → 유량 센서 → s → 펌프 S. 펌프 B = b.
%   b: 체적실 1e-4 m^3 (시작 101325 Pa), 고정 국부 조임 (면적 4e-5 m^2, Cd 0.64, Re_c 150, 포트 면적 1 m^2) → n0.
%   J1 기본값, J2 nozzle_area 2e-4, area_ratio_nozzle_throat 0.4, area_ratio_diffuser 0.3, K_N 0.2, K_S 0.3, K_T 0.45, K_D 0.25.
%   J3은 J1과 같고 국부 조임 면적만 3e-4 m^2 (흡입 정방향).
%   출력: ṁ_A, ṁ_S [kg/s], p_b [Pa].
%   J4 (TL, Nuri 물 표, 섞인 공기 0.5 %): 구동 저장조 (지정 2.5 MPa, 313.15 K, 면적 0.01) → 유량 센서 → a → 펌프 A.
%     흡입 대기 저장조 (293.15 K, 면적 0.01) → 유량 센서 → s → 펌프 S. 펌프 B → b → 흐름 저항 (TL) (5e5 Pa에서 10 kg/s,
%     면적 0.01) → 다른 대기 저장조 n1. 입력이 없어 출력이 일정하다. 출력: ṁ_A, ṁ_S [kg/s], p_b [Pa], T_b [K].
% 포트 (PC 탐침에서 확인): 펌프 LConn [A S], RConn [B]. 압력 원천은 LConn [A 신호], RConn [B]이고 신호는 p_B - p_A다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 2, 101).

names = {'J1', 'J2', 'J3', 'J4'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_jet_pump_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
IL = 'fl_lib/Isothermal Liquid/';
TL = 'fl_lib/Thermal Liquid/';
area = 4e-5;
if strcmp(name, 'J3')
    area = 3e-4;
end
pump = {};
if strcmp(name, 'J2')
    pump = {'nozzle_area', '2e-4', 'area_ratio_nozzle_throat', '0.4', 'area_ratio_diffuser', '0.3', 'loss_coeff_nozzle', '0.2', ...
        'loss_coeff_secondary', '0.3', 'loss_coeff_throat', '0.45', 'loss_coeff_diffuser', '0.25'};
end
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
    'air_fraction', '0'};
load = {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(area), ...
    'restriction_area_unit', 'm^2', 'area', num(1), 'area_unit', 'm^2', 'Cd', '0.64', 'Re_c', '150'};
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2), 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
    {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}}
    {[IL 'Sources/Pressure Source (IL)'], {}, {'n0', 'na'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'na', 'a'}, {'L1', 'R1'}, {}, 1, {'kg/s'}, {}}
    {[IL 'Elements/Reservoir (IL)'], {}, {'ns'}, {'L1'}, {}, [], {}, {}}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'ns', 's'}, {'L1', 'R1'}, {}, 2, {'kg/s'}, {}}
    {'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Jet Pump (IL)', pump, {'a', 's', 'b'}, {'L1', 'L2', 'R1'}, ...
        {}, [], {}, {}}
    {[IL 'Elements/Constant Volume Chamber (IL)'], {'volume', num(1e-4), 'volume_unit', 'm^3'}, {'b'}, {'L1'}, {}, [], {}, ...
        {{{'p_I'}, 101325, 'Pa'}}}
    {[IL 'Elements/Local Restriction (IL)'], load, {'b', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'b'}, ...
        {'L1'}, {}, 3, {'Pa'}, {}}
    };
root = 'n0';
if strcmp(name, 'J4')
    drive = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2.5e6), ...
        'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(313.15), 'reservoir_temperature_unit', 'K', ...
        'area', num(0.01)};
    resistance = {'delta_p_nominal', num(5e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(10), 'area', num(0.01)};
    sensor_off = {'energy_flow_measure', 'false'};
    blocks = {
        {[TL 'Utilities/Thermal Liquid Settings (TL)'], water_settings(0.005), {'ns'}, {'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], drive, {'na'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sensors/Flow Rate Sensor (TL)'], sensor_off, {'na', 'a'}, {'L1', 'R1'}, {}, 1, {'kg/s'}, {}}
        {[TL 'Elements/Reservoir (TL)'], {'area', num(0.01)}, {'ns'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sensors/Flow Rate Sensor (TL)'], sensor_off, {'ns', 's'}, {'L1', 'R1'}, {}, 2, {'kg/s'}, {}}
        {'SimscapeFluids_lib/Thermal Liquid/Pumps & Motors/Jet Pump (TL)', {}, {'a', 's', 'b'}, {'L1', 'L2', 'R1'}, ...
            {}, [], {}, {}}
        {[TL 'Elements/Flow Resistance (TL)'], resistance, {'b', 'n1'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], {'area', num(0.01)}, {'n1'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sensors/Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'b'}, {'L1'}, {}, [3 4], ...
            {'Pa', 'K'}, {}}
        };
    root = 'ns';
end

model = ['lib_fluid_systems_jet_pump_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
if ~strcmp(name, 'J4')
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(1e6), ...
        'bias', num(2e6 - 101325), 'amplitude_unit', 'Pa', 'bias_unit', 'Pa', 'frequency_SI', '1', ...
        'frequency_SI_unit', 'Hz', 'phase', '0');
end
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
add_line(model, solver.RConn(1), nodes(root), 'autorouting', 'on');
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
for other = reshape(setdiff(others, chosen), 1, [])   % 남은 변수가 없으면 (사판) 한 번도 돌지 않는다.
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
