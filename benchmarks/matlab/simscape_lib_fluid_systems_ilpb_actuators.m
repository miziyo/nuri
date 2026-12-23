function model = simscape_lib_fluid_systems_ilpb_actuators(output_folder, name)
% 작업 502f (lib_fluid_systems): Single-Acting Actuator (IL-PB), Double-Acting Actuator (IL-PB) 시험 모델 P1, P2를
% Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_ilpb_actuators()          -> benchmarks/data/simscape_lib_fluid_systems_ilpb_actuators_*.csv
%       model = simscape_lib_fluid_systems_ilpb_actuators([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/ilpb_actuators_fixtures.jl과 같다 (502 L1, L2를 위치 기반으로 옮김).
%   대기 저장조 n0 → 질량 유량 원천 (0.15 sin(2πt) + 0.15 kg/s) → a (방 Af), a → 층류 누설 (d 2e-3, L 0.1 m) → n0.
%   복동은 b (방 Bf) → 층류 누설 → n0. 작동기 B는 Translational World (PB), F는 마디 f.
%   f에 Mass (PB) 5 kg, B–F에 Translational Spring (PB) (2e3 N/m, 쉬는 길이 0.1 m = 막대 길이, 시작 길이 0.12 m)와
%   Translational Damper (PB) 200 N·s/m, f에 절대 기준 운동 센서.
%   작동기: 면적 1e-3 (복동 B 6e-4) m², 사체적 1e-5 (복동 B 2e-5) m³, 행정 0.1 m, 막대 길이 0.1 m,
%   멈춤 강성 1e7 N/m, 감쇠 1e3 N·s/m, 전이 1e-4 m (매끈한 멈춤). 방 Af 시작 압력 p_atm + k 0.02 / S_A, 방 Bf는 대기압.
% R2026a 블록에서 확인: 작동기 포트는 단동 LConn [B Af], RConn [F], 복동 LConn [B Af Bf], RConn [F]다.
%   단동 이름은 piston_area, dead_volume, p_init이고 복동은 접미사가 _Af, _Bf다 (IL 작동기의 _A, _B, p0와 다르다).
%   막대 길이는 rod_length다. 멈춤 모델 hardstop_model의 기본값은 Smooth다 (매끈한 강성·감쇠).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: v_F [m/s], L = x_F − x_B [m], p_A [Pa], (복동) p_B [Pa].

names = {'P1', 'P2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_ilpb_actuators_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
F = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/';
IL = 'fl_lib/Isothermal Liquid/';
TE = 'fl_lib/Translational/Elements/';
TS = 'fl_lib/Translational/Sensors/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
leakage = {'diameter', num(2e-3), 'diameter_unit', 'm', 'length', num(0.1), 'length_unit', 'm'};
p_atm = 101325;
spring_k = 2e3;
start = 0.02;
rod = 0.1;
p_A = p_atm + spring_k * start / 1e-3;
double = strcmp(name, 'P2');
common = {'stroke', num(0.1), 'stroke_unit', 'm', 'rod_length', num(rod), 'rod_length_unit', 'm', ...
    'stiff_coeff', num(1e7), 'damping_coeff', num(1e3), 'transition', num(1e-4), 'transition_unit', 'm'};
if double
    block = 'Double-Acting Actuator (IL-PB)';
    actuator = [{'piston_area_Af', num(1e-3), 'piston_area_Af_unit', 'm^2', 'piston_area_Bf', num(6e-4), ...
        'piston_area_Bf_unit', 'm^2', 'dead_volume_Af', num(1e-5), 'dead_volume_Af_unit', 'm^3', ...
        'dead_volume_Bf', num(2e-5), 'dead_volume_Bf_unit', 'm^3', 'p_init_Af', num(p_A), 'p_init_Af_unit', 'Pa', ...
        'p_init_Bf', num(p_atm), 'p_init_Bf_unit', 'Pa'}, common];
    actuator_nodes = {'g', 'a', 'b', 'f'};
    actuator_ports = {'L1', 'L2', 'L3', 'R1'};
else
    block = 'Single-Acting Actuator (IL-PB)';
    actuator = [{'piston_area', num(1e-3), 'piston_area_unit', 'm^2', 'dead_volume', num(1e-5), ...
        'dead_volume_unit', 'm^3', 'p_init', num(p_A), 'p_init_unit', 'Pa'}, common];
    actuator_nodes = {'g', 'a', 'f'};
    actuator_ports = {'L1', 'L2', 'R1'};
end
% 항목: {라이브러리 경로, 매개변수, 절점, 포트 선택, 입력 원천 이름, 출력 번호, 출력 단위}.
% 포트 선택: 'L2'는 LConn(2), 'R1'은 RConn(1), 'left1', 'right1'은 블록 테두리 왼쪽·오른쪽 첫 포트 (위치 기반 부품).
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}}
    {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}}
    {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {'u1'}, [], {}}
    {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'a', 'n0'}, {'L1', 'R1'}, {}, [], {}}
    {[F block], actuator, actuator_nodes, actuator_ports, {}, [], {}}
    {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'a'}, {'L1'}, {}, 3, {'Pa'}}
    {[TE 'Mass (PB)'], [{'mass', num(5)}, high('v', 0)], {'f'}, {'left1'}, {}, [], {}}
    {[TE 'Translational Spring (PB)'], [{'stiffness', num(spring_k)}, high('length', rod + start), high('rest_length', rod)], ...
        {'g', 'f'}, {'left1', 'right1'}, {}, [], {}}
    {[TE 'Translational Damper (PB)'], {'damping', num(200)}, {'g', 'f'}, {'left1', 'right1'}, {}, [], {}}
    };
if double
    blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], leakage, {'b', 'n0'}, {'L1', 'R1'}, {}, [], {}};
    blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'b'}, {'L1'}, {}, 4, {'Pa'}};
end

model = ['lib_fluid_systems_ilpb_actuators_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Translational/Elements/Translational World (PB)', [model '/World']);
world = get_param([model '/World'], 'PortHandles');
nodes('g') = world.RConn(1);
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.15), 'bias', num(0.15), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:numel(blocks)
    item = blocks{k};
    block_path = sprintf('%s/b%d', model, k);
    add_block(item{1}, block_path);
    set_parameters(block_path, item{2});
    ports = get_param(block_path, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    conserving = zeros(1, numel(item{4}));
    for j = 1:numel(item{4})
        conserving(j) = select_port(block_path, ports, item{4}{j});
    end
    signals = setdiff(handles, conserving, 'stable');
    % 작동기는 쓰지 않는 신호 포트가 있을 수 있다. 다른 블록은 신호 수를 검사한다.
    if ~strcmp(item{1}, [F block]) && numel(signals) ~= numel(item{5}) + numel(item{6})
        error('%s: 신호 포트가 %d개다. 입력 %d개, 출력 %d개를 예상했다 (LConn %d, RConn %d).', item{1}, numel(signals), ...
            numel(item{5}), numel(item{6}), numel(ports.LConn), numel(ports.RConn));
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
% 운동 센서 (절대 기준): 보존 포트는 오른쪽, 출력은 아래쪽 왼쪽부터 v, x다.
sensor = [model '/motion'];
add_block([TS 'Translational Motion Sensor (PB)'], sensor, 'reference', 'foundation.enum.MeasurementReference.absolute');
sides = port_sides(sensor);
nodes = connect_node(model, nodes, 'f', sides.right(1));
add_output(model, sides.bottom(1), 1, 'm/s');
add_output(model, sides.bottom(2), 2, 'm');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function handle = select_port(block, ports, selector)
% 'L2'는 LConn(2), 'R1'은 RConn(1)이다. 'left1', 'right1'은 블록 테두리 위치로 고른다.
if startsWith(selector, 'left') || startsWith(selector, 'right')
    sides = port_sides(block);
    side = regexprep(selector, '\d+$', '');
    index = str2double(selector(numel(side) + 1:end));
    handle = sides.(side)(index);
    return
end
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

function sides = port_sides(block)
% 물리 포트를 블록 테두리 위치로 나누고 변을 따라 정렬한다.
ports = get_param(block, 'PortHandles');
handles = [ports.LConn ports.RConn];
position = get_param(block, 'Position');
names = {'left', 'right', 'top', 'bottom'};
sides = struct('left', [], 'right', [], 'top', [], 'bottom', []);
keys = struct('left', [], 'right', [], 'top', [], 'bottom', []);
for h = handles
    p = get_param(h, 'Position');
    distance = [abs(p(1) - position(1)), abs(p(1) - position(3)), abs(p(2) - position(2)), abs(p(2) - position(4))];
    [~, side_index] = min(distance);
    side = names{side_index};
    sides.(side)(end + 1) = h;
    if side_index <= 2
        keys.(side)(end + 1) = p(2);
    else
        keys.(side)(end + 1) = p(1);
    end
end
for k = 1:numel(names)
    [~, order] = sort(keys.(names{k}));
    sides.(names{k}) = sides.(names{k})(order);
end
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
