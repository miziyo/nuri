function model = simscape_lib_fluid_systems_cylinder_cushion_tl(output_folder, name)
% 작업 502h (lib_fluid_systems): Cylinder Cushion (TL) 시험 모델 K3를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_cylinder_cushion_tl()          -> benchmarks/data/simscape_lib_fluid_systems_cylinder_cushion_tl_K3.csv
%       model = simscape_lib_fluid_systems_cylinder_cushion_tl([], 'K3') -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/cylinder_cushion_tl_fixtures.jl과 같다: 502b T1 (단동 작동기 (TL), 물 표)의
%   공급 쪽에 쿠션. 원천 → s, s → 흐름 저항 → n0, 쿠션 A = s, B = a, C = 바닥, R = 피스톤. a → 흐름 저항 → n0.
%   쿠션 (TL): piston_area 1e-3 m², area_plunger 1e-4 m², length_plunger 0.05 m, x0 0.02 m, area_cushion_orifice 1e-5 m²,
%   area_leak_plunger 1e-7 m², p_crack_differential 1e4 Pa, press_max_differential 1e5 Pa, check_valve_area_max 1e-4 m²,
%   check_valve_area_leak 1e-10 m², smoothing_factor 0.01. 포트 LConn [C A], RConn [R B] (PC 확인).
% 이 파일은 simscape_lib_fluid_systems_fluid_actuators.m의 T1 모델 작성 부분을 옮겨 쿠션을 더했다.
% 출력: v [m/s], x [m], p_a [Pa], T_a [K], p_s [Pa], T_s [K].

names = {'K3'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_cylinder_cushion_tl_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
model_name = name;
name = 'T1';
num = @(value) num2str(value, 17);
TM = 'fl_lib/Mechanical/Translational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
if name(1) == 'X'
    [blocks, inflow] = mixed_blocks(name, num, TM, MS);
else
    double = any(strcmp(name, {'T2', 'G2', 'M2'}));
    p_atm = 101325;
    start = 0.02;
    p_A = p_atm + 2e3 * start / 1e-3;
    port_area = 1e-4;
    switch name(1)
        case 'T'
            medium = 'Thermal Liquid';
            suffix = '(TL)';
            library = 'fl_lib/Thermal Liquid/';
            properties = {[library 'Utilities/Thermal Liquid Settings (TL)'], water_settings(0.005), {'n0'}, {'R1'}, {}, [], {}, {}};
            inflow = [0.15 0.15];
            resistance = {'delta_p_nominal', num(3e6), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.3), ...
                'area', num(port_area)};
            port_areas = {};
            port_areas_double = {};
            reservoir = {'area', num(port_area)};
            source_areas = {'area', num(port_area)};
            initial_names = {'p0', 'T0'};
        case 'G'
            medium = 'Gas';
            suffix = '(G)';
            library = 'fl_lib/Gas/';
            properties = {};
            inflow = [1.5e-3 1.5e-3];
            resistance = {'delta_p_nominal', num(6e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(3e-3), ...
                'area', num(port_area)};
            port_areas = {'area_A', num(port_area), 'area_A_unit', 'm^2'};
            port_areas_double = {'area_A', num(port_area), 'area_A_unit', 'm^2', 'area_B', num(port_area), 'area_B_unit', 'm^2'};
            reservoir = {'area_A', num(port_area)};
            source_areas = {'area_A', num(port_area), 'area_B', num(port_area)};
            initial_names = {'p0', 'T0'};
        otherwise
            medium = 'Moist Air';
            suffix = '(MA)';
            library = 'fl_lib/Moist Air/';
            % Nuri 기본 습공기 표 (moist_air_tables.csv)를 준다. Simscape 기본 표는 포화 압력이 5e-5만큼 달라 결과가 1e-3까지 벌어진다.
            reference_model = moist_air_basic_models('P0');
            properties = {[library 'Utilities/Moist Air Properties (MA)'], reference_model.blocks{1}.params, {'n0'}, {'R1'}, {}, [], {}, {}};
            inflow = [1.5e-3 1.5e-3];
            resistance = {'delta_p_nominal', num(6e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(3e-3), ...
                'area', num(port_area)};
            port_areas = {'area_A', num(port_area), 'area_A_unit', 'm^2'};
            port_areas_double = {'area_A', num(port_area), 'area_A_unit', 'm^2', 'area_B', num(port_area), 'area_B_unit', 'm^2'};
            reservoir = {'area_A', num(port_area)};
            source_areas = {'area_A', num(port_area), 'area_B', num(port_area)};
            initial_names = {'p_init', 'T_init'};
    end
    F = ['SimscapeFluids_lib/' medium '/Actuators/'];
    stop = {'stroke', num(0.1), 'stroke_unit', 'm', 'stiff_coeff', num(1e7), 'damping_coeff', num(1e3), ...
        'transition', num(1e-4), 'transition_unit', 'm'};
    if double
        block = ['Double-Acting Actuator ' suffix];
        actuator = [{'piston_area_A', num(1e-3), 'piston_area_A_unit', 'm^2', 'piston_area_B', num(6e-4), ...
            'piston_area_B_unit', 'm^2', 'dead_volume_A', num(1e-4), 'dead_volume_A_unit', 'm^3', ...
            'dead_volume_B', num(1e-4), 'dead_volume_B_unit', 'm^3', 'x0', num(start), 'x0_unit', 'm', ...
            [initial_names{1} '_A'], num(p_A), [initial_names{1} '_A_unit'], 'Pa', ...
            [initial_names{1} '_B'], num(p_atm), [initial_names{1} '_B_unit'], 'Pa', ...
            [initial_names{2} '_A'], num(293.15), [initial_names{2} '_A_unit'], 'K', ...
            [initial_names{2} '_B'], num(293.15), [initial_names{2} '_B_unit'], 'K'}, port_areas_double, stop];
        actuator_nodes = {'a', 'b', 'r', 'g', 'ha', 'hb'};
        selectors = {'L3', 'R4', 'R3', 'L2', 'L1', 'R2'};
    else
        block = ['Single-Acting Actuator ' suffix];
        actuator = [{'piston_area', num(1e-3), 'piston_area_unit', 'm^2', 'dead_volume', num(1e-4), 'dead_volume_unit', 'm^3', ...
            'x0', num(start), 'x0_unit', 'm', initial_names{1}, num(p_A), [initial_names{1} '_unit'], 'Pa', ...
            initial_names{2}, num(293.15), [initial_names{2} '_unit'], 'K'}, ...
            port_areas, stop];
        actuator_nodes = {'a', 'r', 'g', 'h'};
        selectors = {'L3', 'R2', 'L2', 'L1'};
    end
    sensor = {'temperature', 'true'};
    source = [{'power_spec', 'foundation.enum.power_spec.none'}, source_areas];
    % 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2), 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
    % 작동기의 위치 출력 p는 잇지 않는다. 열 포트 절점 h, ha, hb에는 아무것도 잇지 않는다.
    blocks = {
        {[library 'Elements/Reservoir ' suffix], reservoir, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[library 'Sources/Flow Rate Source ' suffix], source, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
        {[library 'Elements/Flow Resistance ' suffix], resistance, {'a', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[TM 'Mass'], {'mass', num(5), 'mass_unit', 'kg'}, {'r'}, {'X1'}, {}, [], {}, {}}
        {[TM 'Translational Spring'], {'spr_rate', num(2e3), 'spr_rate_unit', 'N/m'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
            {{{'x'}, start, 'm'}}}
        {[TM 'Translational Damper'], {'D', num(200), 'D_unit', 'N/(m/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}}
        {[TM 'Mechanical Translational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
        {[MS 'Ideal Translational Motion Sensor'], {'offset', num(start), 'offset_unit', 'm'}, {'r', 'g'}, {'X1', 'X2'}, {}, ...
            [1 2], {'m/s', 'm'}, {}}
        {[F block], actuator, actuator_nodes, selectors, {}, [], {}, {}}
        {[library 'Sensors/Pressure & Temperature Sensor ' suffix], sensor, {'a'}, {'L1'}, {}, [3 4], {'Pa', 'K'}, {}}
        };
    if ~isempty(properties)
        blocks = [{properties}; blocks];
    end
    % 쿠션: 원천은 s로 넣고, s에 흐름 저항과 센서 (출력 5, 6)를 단다.
    cushion = {'piston_area', num(1e-3), 'piston_area_unit', 'm^2', 'area_plunger', num(1e-4), 'area_plunger_unit', 'm^2', ...
        'length_plunger', num(0.05), 'length_plunger_unit', 'm', 'x0', num(start), 'x0_unit', 'm', ...
        'area_cushion_orifice', num(1e-5), 'area_cushion_orifice_unit', 'm^2', 'area_leak_plunger', num(1e-7), ...
        'area_leak_plunger_unit', 'm^2', 'p_crack_differential', num(1e4), 'p_crack_differential_unit', 'Pa', ...
        'press_max_differential', num(1e5), 'press_max_differential_unit', 'Pa', 'check_valve_area_max', num(1e-4), ...
        'check_valve_area_max_unit', 'm^2', 'check_valve_area_leak', num(1e-10), 'check_valve_area_leak_unit', 'm^2', ...
        'smoothing_factor', num(0.01)};
    blocks{3} = {[library 'Sources/Flow Rate Source ' suffix], source, {'n0', 's'}, {'L1', 'R1'}, {'u1'}, [], {}, {}};
    blocks{end + 1} = {[library 'Elements/Flow Resistance ' suffix], resistance, {'s', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}};
    blocks{end + 1} = {[F 'Auxiliary Components/Cylinder Cushion (TL)'], cushion, {'g', 's', 'r', 'a'}, ...
        {'L1', 'L2', 'R1', 'R2'}, {}, [], {}, {}};
    blocks{end + 1} = {[library 'Sensors/Pressure & Temperature Sensor ' suffix], sensor, {'s'}, {'L1'}, {}, [5 6], ...
        {'Pa', 'K'}, {}};
    if double
        blocks{end + 1} = {[library 'Elements/Flow Resistance ' suffix], resistance, {'b', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}};
        blocks{end + 1} = {[library 'Sensors/Pressure & Temperature Sensor ' suffix], sensor, {'b'}, {'L1'}, {}, [5 6], ...
            {'Pa', 'K'}, {}};
    end
end

model = ['lib_fluid_systems_cylinder_cushion_tl_' model_name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(inflow(1)), 'bias', num(inflow(2)), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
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
    % 작동기만 위치 출력 하나를 잇지 않고 남긴다.
    spare = 0;
    if contains(item{1}, '-Acting Actuator')
        spare = 1;
    end
    if numel(signals) ~= numel(item{5}) + numel(item{6}) + spare
        error('%s: 신호 포트가 %d개다. 입력 %d개, 출력 %d개를 예상했다 (LConn %d, RConn %d).', item{1}, numel(signals), ...
            numel(item{5}), numel(item{6}) + spare, numel(ports.LConn), numel(ports.RConn));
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
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function [blocks, inflow] = mixed_blocks(name, num, TM, MS)
% 502c 혼합 복동 작동기 모델 X1 (G-IL), X2 (TL-G)의 블록 목록이다. 항목 형식은 build_model과 같다.
p_atm = 101325;
start = 0.02;
p_A = p_atm + 2e3 * start / 1e-3;
port_area = 1e-4;
G = 'fl_lib/Gas/';
stop = {'stroke', num(0.1), 'stroke_unit', 'm', 'stiff_coeff', num(1e7), 'damping_coeff', num(1e3), ...
    'transition', num(1e-4), 'transition_unit', 'm'};
actuator = [{'piston_area_A', num(1e-3), 'piston_area_A_unit', 'm^2', 'piston_area_B', num(6e-4), ...
    'piston_area_B_unit', 'm^2', 'dead_volume_A', num(1e-4), 'dead_volume_A_unit', 'm^3', ...
    'dead_volume_B', num(1e-4), 'dead_volume_B_unit', 'm^3', 'x0', num(start), 'x0_unit', 'm', ...
    'p0_A', num(p_A), 'p0_A_unit', 'Pa', 'p0_B', num(p_atm), 'p0_B_unit', 'Pa', 'T0_B', num(293.15), 'T0_B_unit', 'K', ...
    'area_B', num(port_area), 'area_B_unit', 'm^2'}, stop];
gas_resistance = {'delta_p_nominal', num(6e5), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(3e-3), ...
    'area', num(port_area)};
if strcmp(name, 'X1')
    IL = 'fl_lib/Isothermal Liquid/';
    inflow = [0.05 0.05];
    properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
        'air_fraction', '0'};
    leakage = {'diameter', num(2e-3), 'diameter_unit', 'm', 'length', num(0.1), 'length_unit', 'm'};
    absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
    side_A = {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
        {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'a', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
        };
    block = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/Double-Acting Actuator (G-IL)';
    actuator_nodes = {'a', 'b', 'r', 'g', 'h'};
    selectors = {'R2', 'R3', 'R1', 'L1', 'L3'};
    sensor_A = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'a'}, {'L1'}, {}, 3, {'Pa'}, {}};
    outputs_B = [4 5];
else
    TL = 'fl_lib/Thermal Liquid/';
    inflow = [0.15 0.15];
    tl_resistance = {'delta_p_nominal', num(3e6), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.3), ...
        'area', num(port_area)};
    side_A = {
        {[TL 'Utilities/Thermal Liquid Settings (TL)'], water_settings(0.005), {'n0'}, {'R1'}, {}, [], {}, {}}
        {[TL 'Elements/Reservoir (TL)'], {'area', num(port_area)}, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[TL 'Sources/Flow Rate Source (TL)'], {'power_spec', 'foundation.enum.power_spec.none', 'area', num(port_area)}, {'n0', 'a'}, ...
            {'L1', 'R1'}, {'u1'}, [], {}, {}}
        {[TL 'Elements/Flow Resistance (TL)'], tl_resistance, {'a', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
        };
    actuator = [actuator, {'T0_A', num(293.15), 'T0_A_unit', 'K'}];
    block = 'SimscapeFluids_lib/Thermal Liquid/Actuators/Double-Acting Actuator (TL-G)';
    actuator_nodes = {'a', 'b', 'r', 'g', 'ha', 'hb'};
    selectors = {'L3', 'R4', 'R3', 'L2', 'L1', 'R2'};
    sensor_A = {[TL 'Sensors/Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'a'}, {'L1'}, {}, [3 4], ...
        {'Pa', 'K'}, {}};
    outputs_B = [5 6];
end
% 기체 방 B는 저장조 n1을 따로 둔다. 작동기가 두 매질을 한 물리 회로망으로 잇는다.
blocks = [side_A; {
    {[G 'Elements/Reservoir (G)'], {'area_A', num(port_area)}, {'n1'}, {'L1'}, {}, [], {}, {}}
    {[G 'Elements/Flow Resistance (G)'], gas_resistance, {'b', 'n1'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[TM 'Mass'], {'mass', num(5), 'mass_unit', 'kg'}, {'r'}, {'X1'}, {}, [], {}, {}}
    {[TM 'Translational Spring'], {'spr_rate', num(2e3), 'spr_rate_unit', 'N/m'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
        {{{'x'}, start, 'm'}}}
    {[TM 'Translational Damper'], {'D', num(200), 'D_unit', 'N/(m/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}}
    {[TM 'Mechanical Translational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
    {[MS 'Ideal Translational Motion Sensor'], {'offset', num(start), 'offset_unit', 'm'}, {'r', 'g'}, {'X1', 'X2'}, {}, ...
        [1 2], {'m/s', 'm'}, {}}
    {block, actuator, actuator_nodes, selectors, {}, [], {}, {}}
    sensor_A
    {[G 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'b'}, {'L1'}, {}, outputs_B, {'Pa', 'K'}, {}}
    }];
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
