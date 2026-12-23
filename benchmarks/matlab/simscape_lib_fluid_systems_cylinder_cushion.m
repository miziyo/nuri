function model = simscape_lib_fluid_systems_cylinder_cushion(output_folder, name)
% 작업 502g (lib_fluid_systems): Cylinder Cushion (IL) 시험 모델 K1을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_cylinder_cushion()          -> benchmarks/data/simscape_lib_fluid_systems_cylinder_cushion_K1.csv
%       model = simscape_lib_fluid_systems_cylinder_cushion([], 'K1') -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/cylinder_cushion_fixtures.jl과 같다: 502 L1 (단동 작동기 (IL))의 공급 쪽에 쿠션.
%   대기 저장조 n0 → 질량 유량 원천 (0.15 sin(2πt) + 0.15 kg/s) → s, s → 층류 누설 (d 2e-3, L 0.1 m) → n0.
%   쿠션 A = s, B = a (작동기 방), C = 바닥, R = 피스톤 r. a → 층류 누설 → n0.
%   쿠션: area_plunger 1e-4 m², length_plunger 0.05 m, x0 0.02 m, area_cushion_orifice 1e-5 m², area_leak_plunger 1e-7 m²,
%   p_crack_differential 1e4 Pa, press_max_differential 1e5 Pa, check_valve_area_max 1e-4 m², check_valve_area_leak 1e-10 m²,
%   smoothing_factor 0.01, 방향 양. 쿠션 포트 LConn [C A], RConn [R B] (PC 확인, 2026-12-23).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: 상대 속도 [m/s], 변위 [m], p_a [Pa], p_s [Pa] (절대).

names = {'K1'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_cylinder_cushion_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
F = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/';
IL = 'fl_lib/Isothermal Liquid/';
TM = 'fl_lib/Mechanical/Translational Elements/';
RM = 'fl_lib/Mechanical/Rotational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
leakage = {'diameter', num(2e-3), 'diameter_unit', 'm', 'length', num(0.1), 'length_unit', 'm'};
start = 0.02;
double = false;
rotary = false;
p_atm = 101325;
if rotary
    factor_A = 1e-5;
    factor_B = 6e-6;
    spring_k = 50;
    p_A = p_atm + spring_k * start / factor_A;
    stop = {'stroke', num(0.1), 'stroke_unit', 'rad', 'stiff_coeff', num(1e5), 'damping_coeff', num(10), ...
        'transition', num(1e-3), 'transition_unit', 'rad'};
    if double
        block = 'Double-Acting Rotary Actuator (IL)';
        actuator = [{'volume_displacement_A', num(factor_A), 'volume_displacement_A_unit', 'm^3/rad', ...
            'volume_displacement_B', num(factor_B), 'volume_displacement_B_unit', 'm^3/rad', ...
            'dead_volume_A', num(1e-5), 'dead_volume_A_unit', 'm^3', 'dead_volume_B', num(2e-5), 'dead_volume_B_unit', 'm^3'}, stop];
        initials = {'theta0', num(start), 'theta0_unit', 'rad', 'p0_A', num(p_A), 'p0_A_unit', 'Pa', ...
            'p0_B', num(p_atm), 'p0_B_unit', 'Pa'};
    else
        block = 'Single-Acting Rotary Actuator (IL)';
        actuator = [{'volume_displacement', num(factor_A), 'volume_displacement_unit', 'm^3/rad', ...
            'dead_volume', num(1e-5), 'dead_volume_unit', 'm^3'}, stop];
        initials = {'theta0', num(start), 'theta0_unit', 'rad', 'p0', num(p_A), 'p0_unit', 'Pa'};
    end
    load = {
        {[RM 'Inertia'], {'inertia', num(0.01), 'inertia_unit', 'kg*m^2'}, {'r'}, {'X1'}, {}, [], {}, {}}
        {[RM 'Rotational Spring'], {'spr_rate', num(spring_k), 'spr_rate_unit', 'N*m/rad'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
            {{{'phi'}, start, 'rad'}}}
        {[RM 'Rotational Damper'], {'D', num(2), 'D_unit', 'N*m/(rad/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}}
        {[RM 'Mechanical Rotational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
        {[MS 'Ideal Rotational Motion Sensor'], {'offset', num(start), 'offset_unit', 'rad'}, {'r', 'g'}, {'X1', 'X2'}, {}, ...
            [1 2], {'rad/s', 'rad'}, {}}
        };
else
    factor_A = 1e-3;
    factor_B = 6e-4;
    spring_k = 2e3;
    p_A = p_atm + spring_k * start / factor_A;
    stop = {'stroke', num(0.1), 'stroke_unit', 'm', 'stiff_coeff', num(1e7), 'damping_coeff', num(1e3), ...
        'transition', num(1e-4), 'transition_unit', 'm'};
    if double
        block = 'Double-Acting Actuator (IL)';
        actuator = [{'piston_area_A', num(factor_A), 'piston_area_A_unit', 'm^2', 'piston_area_B', num(factor_B), ...
            'piston_area_B_unit', 'm^2', 'dead_volume_A', num(1e-5), 'dead_volume_A_unit', 'm^3', ...
            'dead_volume_B', num(2e-5), 'dead_volume_B_unit', 'm^3'}, stop];
        initials = {'x0', num(start), 'x0_unit', 'm', 'p0_A', num(p_A), 'p0_A_unit', 'Pa', ...
            'p0_B', num(p_atm), 'p0_B_unit', 'Pa'};
    else
        block = 'Single-Acting Actuator (IL)';
        actuator = [{'piston_area', num(factor_A), 'piston_area_unit', 'm^2', 'dead_volume', num(1e-5), ...
            'dead_volume_unit', 'm^3'}, stop];
        initials = {'x0', num(start), 'x0_unit', 'm', 'p0', num(p_A), 'p0_unit', 'Pa'};
    end
    load = {
        {[TM 'Mass'], {'mass', num(5), 'mass_unit', 'kg'}, {'r'}, {'X1'}, {}, [], {}, {}}
        {[TM 'Translational Spring'], {'spr_rate', num(spring_k), 'spr_rate_unit', 'N/m'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
            {{{'x'}, start, 'm'}}}
        {[TM 'Translational Damper'], {'D', num(200), 'D_unit', 'N/(m/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}}
        {[TM 'Mechanical Translational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
        {[MS 'Ideal Translational Motion Sensor'], {'offset', num(start), 'offset_unit', 'm'}, {'r', 'g'}, {'X1', 'X2'}, {}, ...
            [1 2], {'m/s', 'm'}, {}}
        };
end
if double
    liquid_nodes = {'a', 'b', 'r', 'g'};
    selectors = {'L2', 'R3', 'R2', 'L1'};
else
    liquid_nodes = {'a', 'r', 'g'};
    selectors = {'L2', 'R2', 'L1'};
end
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2, X1 = [LConn RConn](1)), 입력 원천 이름, 출력 번호,
%        출력 단위, 시작값 목록}. 작동기의 위치 출력 p는 잇지 않는다.
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
    {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}}
    {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
    {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'a', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[F block], [actuator, initials], liquid_nodes, selectors, {}, [], {}, {}}
    {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'a'}, {'L1'}, {}, 3, {'Pa'}, {}}
    };
if double
    blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'b', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}};
    blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'b'}, {'L1'}, {}, 4, {'Pa'}, {}};
end
cushion = {'area_plunger', num(1e-4), 'area_plunger_unit', 'm^2', 'length_plunger', num(0.05), 'length_plunger_unit', 'm', ...
    'x0', num(start), 'x0_unit', 'm', 'area_cushion_orifice', num(1e-5), 'area_cushion_orifice_unit', 'm^2', ...
    'area_leak_plunger', num(1e-7), 'area_leak_plunger_unit', 'm^2', 'p_crack_differential', num(1e4), ...
    'p_crack_differential_unit', 'Pa', 'press_max_differential', num(1e5), 'press_max_differential_unit', 'Pa', ...
    'check_valve_area_max', num(1e-4), 'check_valve_area_max_unit', 'm^2', 'check_valve_area_leak', num(1e-10), ...
    'check_valve_area_leak_unit', 'm^2', 'smoothing_factor', num(0.01)};
% 원천은 s로 넣고, s에 누설과 압력 센서 (출력 4)를 단다. 쿠션 포트 LConn [C A], RConn [R B].
blocks{3} = {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 's'}, {'L1', 'R1'}, {'u1'}, [], {}, {}};
blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'s', 'n0'}, {'L1', 'R1'}, {}, [], {}, {}};
blocks{end + 1} = {[F 'Auxiliary Components/Cylinder Cushion (IL)'], cushion, {'g', 's', 'r', 'a'}, {'L1', 'L2', 'R1', 'R2'}, ...
    {}, [], {}, {}};
blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'s'}, {'L1'}, {}, 4, {'Pa'}, {}};
blocks = [blocks; load];

model = ['lib_fluid_systems_cylinder_cushion_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.15), 'bias', num(0.15), ...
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
    if strcmp(item{1}, [F block])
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
        source = get_param([model '/' item{5}{j}], 'PortHandles');
        add_line(model, source.RConn(1), signals(j), 'autorouting', 'on');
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
