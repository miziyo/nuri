function model = simscape_lib_fluid_systems_air_muscle(output_folder, name)
% 작업 502i (lib_fluid_systems): Air Muscle Actuator (G) 시험 모델 U1, U2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_air_muscle()          -> benchmarks/data/simscape_lib_fluid_systems_air_muscle_*.csv
%       model = simscape_lib_fluid_systems_air_muscle([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/air_muscle_fixtures.jl과 같다.
%   근육 포트 A는 마디 a (압력·온도 센서만, 닫힌 근육), 열 포트 H는 전도 (면적 0.05 m^2, 두께 1e-3 m, k 0.2 W/(m*K))로
%   이상 온도원 293.15 K에 잇는다. R은 마디 r, C는 바닥. r에 질량, r–바닥에 스프링 1e4 N/m (시작 변형 0)·감쇠기 100 N·s/m,
%   운동 센서 (offset 0), 이상 힘 원천 u(t) = U sin(2πt) [N] (양이면 r을 민다, 근육을 늘린다).
%   U1: 질량 2 kg, 시작 압력 5e5 Pa, U = 300 N. U2: 질량 20 kg, 시작 압력 3e5 Pa, U = 1500 N (긴 끝 정지 장치에 닿는다).
%   근육: braid_length_nom 0.65 m, turn_count 4.7, t_k 0.75 mm, actuator_length_init 0.575 m, area_A 0.01 m^2,
%   braid_stiff 1e6 N/m, braid_damp 1e4 N·s/m, 망 신축 Inelastic, 시작 온도 293.15 K. 기체 물성은 블록 없이 기본값.
% 포트 (PC 조사): 근육 LConn [A C H], RConn [R]. 힘 원천과 온도원의 포트 순서는 추정이다 (틀리면 포트 수를 오류 문구에 넣는다).
%   힘 원천 방향이 Nuri와 반대이면 U1의 x가 처음에 커진다 (Nuri는 근육이 당겨 x가 줄어든다). 그때는 R, C 선택을 바꾼다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: v [m/s], x [m], p [Pa], T [K].

names = {'U1', 'U2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_air_muscle_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
TM = 'fl_lib/Mechanical/Translational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
MO = 'fl_lib/Mechanical/Mechanical Sources/';
TH = 'fl_lib/Thermal/';
G = 'fl_lib/Gas/';
switch name
    case 'U1'
        mass = 2;
        start_pressure = 5e5;
        force = 300;
    otherwise
        mass = 20;
        start_pressure = 3e5;
        force = 1500;
end
muscle = {'actuator_length_init', num(0.575), 'actuator_length_init_unit', 'm', 'braid_length_nom', num(0.65), ...
    'braid_length_nom_unit', 'm', 'turn_count', num(4.7), 'model_stretch', 'fluids.gas.actuators.enum.BraidStretching.Inelastic', ...
    't_k', num(0.75), 't_k_unit', 'mm', 'area_A', num(0.01), 'area_A_unit', 'm^2', 'braid_stiff', num(1e6), ...
    'braid_stiff_unit', 'N/m', 'braid_damp', num(1e4), 'braid_damp_unit', 'N/(m/s)'};
initials = {{{'p_I'}, start_pressure, 'Pa'}, {{'T_I'}, 293.15, 'K'}};
conduction = {'area', num(0.05), 'area_unit', 'm^2', 'thickness', num(1e-3), 'thickness_unit', 'm', 'th_cond', num(0.2), ...
    'th_cond_unit', 'W/(m*K)'};
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2), 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
blocks = {
    {[MO 'Ideal Force Source'], {}, {'g', 'r'}, {'L2', 'R1'}, {'u1'}, [], {}, {}}
    {[TM 'Mass'], {'mass', num(mass), 'mass_unit', 'kg'}, {'r'}, {'X1'}, {}, [], {}, {}}
    {[TM 'Translational Spring'], {'spr_rate', num(1e4), 'spr_rate_unit', 'N/m'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, ...
        {{{'x'}, 0, 'm'}}}
    {[TM 'Translational Damper'], {'D', num(100), 'D_unit', 'N/(m/s)'}, {'r', 'g'}, {'X1', 'X2'}, {}, [], {}, {}}
    {[TM 'Mechanical Translational Reference'], {}, {'g'}, {'X1'}, {}, [], {}, {}}
    {[MS 'Ideal Translational Motion Sensor'], {}, {'r', 'g'}, {'X1', 'X2'}, {}, [1 2], {'m/s', 'm'}, {}}
    {'SimscapeFluids_lib/Gas/Actuators/Air Muscle Actuator (G)', muscle, {'a', 'g', 'h', 'r'}, {'L1', 'L2', 'L3', 'R1'}, ...
        {}, [], {}, initials}
    {[TH 'Thermal Elements/Conductive Heat Transfer'], conduction, {'h', 'amb'}, {'L1', 'R1'}, {}, [], {}, {}}
    {[TH 'Thermal Sources/Ideal Temperature Source'], {}, {'tg', 'amb'}, {'L2', 'R1'}, {'t1'}, [], {}, {}}
    {[TH 'Thermal Elements/Thermal Reference'], {}, {'tg'}, {'X1'}, {}, [], {}, {}}
    {[G 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'a'}, {'L1'}, {}, [3 4], {'Pa', 'K'}, {}}
    };

model = ['lib_fluid_systems_air_muscle_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(force), 'bias', '0', ...
    'amplitude_unit', 'N', 'bias_unit', 'N', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/t1'], 'constant', num(293.15), 'constant_unit', 'K');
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
add_line(model, solver.RConn(1), nodes('a'), 'autorouting', 'on');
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
