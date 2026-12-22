function model = simscape_lib_fluid_systems_tl_accumulators(output_folder, name)
% 작업 504b (lib_fluid_systems): Gas-Charged Accumulator (TL), Tank (TL) 시험 모델 C1을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_tl_accumulators()          -> benchmarks/data/simscape_lib_fluid_systems_tl_accumulators_C1.csv
%       model = simscape_lib_fluid_systems_tl_accumulators([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/tl_accumulators_fixtures.jl의 C1과 같다. 물성은 기본 물 표를 Thermal Liquid Settings (TL)로 준다.
% 매개변수 이름이 틀리면 그 블록의 대화 상자 매개변수 이름 목록을 오류 문구에 넣고 멈춘다.
% 포트 수가 예상과 다르면 블록 경로와 LConn, RConn 수를 오류 문구에 넣고 멈춘다.
% 주의 (PC에서 확인 필요): Tank (TL)과 Gas-Charged Accumulator (TL)의 열 포트 H와 출력 T의 위치, 시작값 변수 이름
%   (축압기 압력·온도, 탱크 부피·온도), Convective Heat Transfer의 매개변수 이름은 추정이다.
%   Tank (IL)은 LConn [A (B) V L (P)]였다 (504). 시작값은 원하는 변수만 High, 나머지는 None으로 둔다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: p_a [Pa], T_acc [K], V [m^3], L [m], T_tank [K], 출구 mdot [kg/s], p_t [Pa].

names = {'C1'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_tl_accumulators_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
F = 'SimscapeFluids_lib/Thermal Liquid/Tanks & Accumulators/';
E = 'fl_lib/Thermal Liquid/Elements/';
S = 'fl_lib/Thermal Liquid/Sources/';
N = 'fl_lib/Thermal Liquid/Sensors/';
U = 'fl_lib/Thermal Liquid/Utilities/';
TH = 'fl_lib/Thermal/';
% 입구 저장조: 대기압, 330 K. 출구 저장조: 대기압, 300 K. 포트 면적 0.01 m^2.
inlet = {'reservoir_temperature', num(330), 'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2'};
outlet = {'reservoir_temperature', num(300), 'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2'};
% 유량 원천: 제어 질량 유량, 일률 없음.
source = {'power_spec', 'foundation.enum.power_spec.none'};
% 축압기: V_T 1e-3 m^3, V_dead 3e-4 m^3, 게이지 충전 1 MPa, k 1.4, 포트 1e-2 m^2, 멈춤 1e4 MPa/m^3, 감쇠 1e4 MPa*s/m^6.
% 시작: 2 MPa, 300 K.
accumulator = {'capacity', num(1e-3), 'capacity_unit', 'm^3', 'dead_volume', num(3e-4), 'dead_volume_unit', 'm^3', ...
    'p_precharge_gauge', num(1e6), 'p_precharge_gauge_unit', 'Pa', 'k_sh', num(1.4), 'area', num(0.01), 'area_unit', 'm^2', ...
    'stiff_coeff', num(1e10), 'stiff_coeff_unit', 'Pa/m^3', 'damping_coeff', num(1e10), 'damping_coeff_unit', 'Pa*s/m^6'};
accumulator_initial = {{{'p_I', 'p_L', 'p'}, 2e6, 'Pa'}, {{'T_I', 'T_L', 'T'}, 300, 'K'}};
% 탱크: 대기압, 단면적 1e-3 m^2, 입구 A (0.1 m), B (0.05 m), 면적 1e-3 m^2. 시작: 1e-3 m^3, 300 K. 높이 검사 끔.
tank = {'num_inlet', '2', 'pressure_spec', '1', 'volume_spec', '1', 'tank_area', num(1e-3), 'tank_area_unit', 'm^2', ...
    'inlet_heights_AB', vec([0.1 0.05]), 'inlet_heights_AB_unit', 'm', 'inlet_areas_AB', vec([1e-3 1e-3]), ...
    'inlet_areas_AB_unit', 'm^2', 'g', num(9.81), 'level_check', 'simscape.enum.assert.action.none'};
tank_initial = {{{'volume', 'V_liquid', 'V'}, 1e-3, 'm^3'}, {{'T', 'T_I', 'T_L'}, 300, 'K'}};
% 출구 흐름 저항: 1e4 Pa at 1 kg/s, 포트 1e-3 m^2. 벽 대류: 1 m^2, 1000 W/(m^2*K), 바깥 280 K.
resistance = {'delta_p_nominal', num(1e4), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(1), 'area', num(1e-3)};
wall = {'area', num(1), 'area_unit', 'm^2', 'heat_tr_coeff', num(1000), 'heat_tr_coeff_unit', 'W/(m^2*K)'};

% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택, 입력 원천 이름, 출력 번호, 출력 단위, 시작값}
% 보존 포트를 뺀 나머지 핸들을 [LConn RConn] 순으로 입력에, 그다음 출력에 쓴다.
% 유량 원천 (TL) LConn [A M], RConn [B] (503에서 확인). 유량 센서 (TL) LConn1 A, RConn1 B, RConn2 M.
% 압력·온도 센서 (TL) LConn1 A, RConn1 P. 온도 센서 LConn1 A, RConn1 B, RConn2 T. 온도 원천 LConn1.
blocks = {
    {[U 'Thermal Liquid Settings (TL)'], water_settings(), {'n0'}, {'R1'}, {}, [], {}, {}}
    {[E 'Reservoir (TL)'], inlet, {'n0'}, {'L1'}, {}, [], {}, {}}
    {[S 'Flow Rate Source (TL)'], source, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
    {[F 'Gas-Charged Accumulator (TL)'], accumulator, {'a', 'h1'}, {'L1', 'R1'}, {}, [], {}, accumulator_initial}
    {[N 'Pressure & Temperature Sensor (TL)'], {}, {'a'}, {'L1'}, {}, 1, {'Pa'}, {}}
    {[TH 'Thermal Elements/Thermal Reference'], {}, {'tg'}, {'L1'}, {}, [], {}, {}}
    {[TH 'Thermal Sensors/Temperature Sensor'], {}, {'h1', 'tg'}, {'L1', 'R1'}, {}, 2, {'K'}, {}}
    {[S 'Flow Rate Source (TL)'], source, {'n0', 's'}, {'L1', 'R1'}, {'u2'}, [], {}, {}}
    {[F 'Tank (TL)'], tank, {'s', 't', 'h2'}, {'L1', 'L2', 'R1'}, {}, [3, 4, 5], {'m^3', 'm', 'K'}, tank_initial}
    {[N 'Flow Rate Sensor (TL)'], {}, {'t', 'l'}, {'L1', 'R1'}, {}, 6, {'kg/s'}, {}}
    {[E 'Flow Resistance (TL)'], resistance, {'l', 'out'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[E 'Reservoir (TL)'], outlet, {'out'}, {'L1'}, {}, [], {}, {}}
    {[N 'Pressure & Temperature Sensor (TL)'], {}, {'t'}, {'L1'}, {}, 7, {'Pa'}, {}}
    {[TH 'Thermal Elements/Convective Heat Transfer'], wall, {'h2', 'amb'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[TH 'Thermal Sources/Temperature Source'], {'temperature', num(280)}, {'amb'}, {'L1'}, {}, [], {}, {}}
    };
output = 7;

model = ['lib_fluid_systems_tl_accumulators_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
% 원천 질량 유량: 축압기 0.2 sin(2πt) + 0.5, 탱크 0.5 sin(2πt) + 1 [kg/s].
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.2), 'bias', num(0.5), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(0.5), 'bias', num(1), ...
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
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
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
