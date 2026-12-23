function model = simscape_lib_fluid_systems_rotating_actuators(output_folder, name)
% 작업 502d (lib_fluid_systems): Rotating Single-Acting Actuator (IL) 시험 모델 W1과, 같은 회로를 Rotating Channel (IL),
% Rotating Cylinder Force (IL), Single-Acting Actuator (IL)로 따로 이은 W2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_rotating_actuators()          -> benchmarks/data/simscape_lib_fluid_systems_rotating_actuators_*.csv
%       model = simscape_lib_fluid_systems_rotating_actuators([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/rotating_actuators_fixtures.jl과 같다.
%   대기 저장조 n0 → 질량 유량 원천 (0.03 sin(2πt) + 0.03 kg/s) → a (축) → 회전 관 → c (방), c → 층류 누설 → n0.  (W1의 누설은 아래 참고)
%   축 각속도 W(t) = 100 sin(2πt) + 300 rad/s. 피스톤 R에 질량 5 kg, R–바닥에 스프링 2e4 N/m (시작 변형 0.02 m),
%   감쇠기 500 N·s/m, 운동 센서 (offset 0.02 m). 케이스 C는 바닥.
%   피스톤 r_o 0.05, r_i 0.02 m, 유체 반지름 r_p 0.03 m, 관 면적 1e-5 m^2, C_d 0.64, Re_c 150, 행정 0.1 m,
%   사체적 1e-5 m^3, 멈춤 강성 1e7, 감쇠 1e3, 전이 1e-4 m, x0 0.02 m, 방 시작 압력 p_atm + 2e4*0.02/S.
%   W2의 회전 관은 r_B = r_p, 작동기 피스톤 면적 S = π (r_o^2 − r_i^2).
% R2026a 블록에서 확인: 포트는 회전 작동기 LConn [W C A], RConn [p R], 회전 관 LConn [W B], RConn [A],
%   원심 힘 LConn [W C X], RConn [R]이다. 틀리면 대화 상자 이름 목록을 오류 문구에 넣는다.
%   W1의 방은 블록 안에 있어 밖에서 이을 수 없다. 그래서 W1만 누설을 축 a → n0에 두고, p_c는 simlog
%   (작동기 블록의 actuator.A.p)에서 읽는다. W2는 방 c에서 누설하고 p_c를 센서로 잰다. 두 모델의 회로가 다르다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: v [m/s], x [m], p_a [Pa], p_c [Pa].

names = {'W1', 'W2'};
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
    if strcmp(names{n}, 'W1')
        % 작동기는 b10이다. 기록 시각은 출력 시각과 같다.
        chamber_pressure = out.simlog.b10.actuator.A.p.series;
        data = [data, interp1(chamber_pressure.time, chamber_pressure.values('Pa'), out.tout(:), 'linear')];
    end
    header = cell(1, size(data, 2));
    header{1} = 't_s';
    for k = 2:size(data, 2)
        header{k} = sprintf('y%d', k - 1);
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_rotating_actuators_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
F = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/';
AUX = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/Auxiliary Components/';
IL = 'fl_lib/Isothermal Liquid/';
TM = 'fl_lib/Mechanical/Translational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
leakage = {'diameter', num(2e-3), 'diameter_unit', 'm', 'length', num(0.1), 'length_unit', 'm'};
start = 0.02;
p_atm = 101325;
r_outer = 0.05;
r_inner = 0.02;
r_fluid = 0.03;
area = pi * (r_outer^2 - r_inner^2);
spring_k = 2e4;
leakage_node = 'c';
if strcmp(name, 'W1')
    leakage_node = 'a';
end
p_c = p_atm + spring_k * start / area;
stop = {'stroke', num(0.1), 'stroke_unit', 'm', 'stiff_coeff', num(1e7), 'damping_coeff', num(1e3), ...
    'transition', num(1e-4), 'transition_unit', 'm', 'dead_volume', num(1e-5), 'dead_volume_unit', 'm^3', ...
    'x0', num(start), 'x0_unit', 'm', 'p0', num(p_c), 'p0_unit', 'Pa'};
radii = {'r_outer', num(r_outer), 'r_outer_unit', 'm', 'r_inner', num(r_inner), 'r_inner_unit', 'm', ...
    'r_fluid', num(r_fluid), 'r_fluid_unit', 'm'};
orifice = {'Cd', num(0.64), 'Re_c', num(150)};
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2, X1 = [LConn RConn](1)), 입력 원천 이름, 출력 번호,
%        출력 단위, 시작값 목록, 남기는 신호 포트 수}. 작동기의 위치 출력 p는 잇지 않는다.
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}, 0}
    {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}, 0}
    {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}, {}, 0}
    {[IL 'Elements/Laminar Leakage (IL)'], leakage, {leakage_node, 'n0'}, {'L1', 'R1'}, {}, [], {}, {}, 0}
    {[TM 'Mass'], {'mass', num(5), 'mass_unit', 'kg'}, {'r'}, {'X1'}, {}, [], {}, {}, 0}
    {[TM 'Translational Spring'], {'spr_rate', num(spring_k), 'spr_rate_unit', 'N/m'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
        {{{'x'}, start, 'm'}}, 0}
    {[TM 'Translational Damper'], {'D', num(500), 'D_unit', 'N/(m/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}, 0}
    {[TM 'Mechanical Translational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}, 0}
    {[MS 'Ideal Translational Motion Sensor'], {'offset', num(start), 'offset_unit', 'm'}, {'r', 'g'}, {'X1', 'X2'}, {}, ...
        [1 2], {'m/s', 'm'}, {}, 0}
    };
if strcmp(name, 'W1')
    actuator = [radii, {'area_fluid', num(1e-5), 'area_fluid_unit', 'm^2'}, orifice, stop];
    blocks{end + 1} = {[F 'Rotating Single-Acting Actuator (IL)'], actuator, {'a', 'r', 'g'}, {'L3', 'R2', 'L2'}, ...
        {'w1'}, [], {}, {}, 1};
else
    channel = [{'channel_area', num(1e-5), 'channel_area_unit', 'm^2', 'r_B', num(r_fluid), 'r_B_unit', 'm'}, orifice];
    blocks{end + 1} = {[AUX 'Rotating Channel (IL)'], channel, {'a', 'c'}, {'R1', 'L2'}, {'w1'}, [], {}, {}, 0};
    blocks{end + 1} = {[AUX 'Rotating Cylinder Force (IL)'], radii, {'c', 'g', 'r'}, {'L3', 'L2', 'R1'}, {'w1'}, [], {}, {}, 0};
    actuator = [{'piston_area', num(area), 'piston_area_unit', 'm^2'}, stop];
    blocks{end + 1} = {[F 'Single-Acting Actuator (IL)'], actuator, {'c', 'r', 'g'}, {'L2', 'R2', 'L1'}, {}, [], {}, {}, 1};
end
blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'a'}, {'L1'}, {}, 3, {'Pa'}, {}, 0};
if strcmp(name, 'W2')
    blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'c'}, {'L1'}, {}, 4, {'Pa'}, {}, 0};
end

model = ['lib_fluid_systems_rotating_actuators_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.03), 'bias', num(0.03), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/w1'], 'amplitude', num(100), 'bias', num(300), ...
    'amplitude_unit', 'rad/s', 'bias_unit', 'rad/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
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
    if numel(signals) ~= numel(item{5}) + numel(item{6}) + item{9}
        error('%s: 신호 포트가 %d개다. 입력 %d개, 출력 %d개를 예상했다 (LConn %d, RConn %d).', item{1}, numel(signals), ...
            numel(item{5}), numel(item{6}) + item{9}, numel(ports.LConn), numel(ports.RConn));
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
if strcmp(name, 'W1')
    set_param(model, 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog');
end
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
