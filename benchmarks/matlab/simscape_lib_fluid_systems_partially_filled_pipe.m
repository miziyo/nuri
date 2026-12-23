function model = simscape_lib_fluid_systems_partially_filled_pipe(output_folder, name)
% 작업 501l (lib_fluid_systems): Partially Filled Pipe (IL) 시험 모델 PF1, PF2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_partially_filled_pipe()          -> benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_*.csv
%       model = simscape_lib_fluid_systems_partially_filled_pipe([], name) -> 모델만 만든다.
% 식은 탐침 기록으로 찾았다 (simscape_lib_fluid_systems_partially_filled_pipe_probe.m, docs/reports/501l-partially-filled-pipe-probe.md).
% 모델은 benchmarks/lib_fluid_systems/partially_filled_pipe_fixtures.jl과 같다.
%   물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0. 대기 저장조 n0 = 포트 A (p_A = 대기압).
%   압력 원천 (n0 → nb, p_nb − p_n0 = u1(t)), u1 = 30000 + 15000 sin(πt) Pa. nb → 유량 센서 → b → 관 B.
%   포트 A 쪽에도 유량 센서 (a → n0). 관: 기본값 (길이 5, 면적 0.01, D_h 0.1128, 높이 차 5, L_add 1, 거칠기 15e-6),
%   시작 수위 5 m (잠긴 채 시작하면 수위가 높이 차와 같아야 한다, 아니면 시작 오류). 액위 신호 AL: PF1 = 1 m (잠김), PF2 = 0.5 sin(πt/2 + π/4) m (잠김 → 드러남 (1.5 s) → 잠김 (3.5 s)).
%   PF2는 3.5 s에 수위 2.11 m로 다시 잠겨 수위 검사 경고가 한 번 난다 (시뮬레이션은 계속된다).
%   출력: ṁ_A (관 → a → n0 방향 센서 기준 그대로), ṁ_B [kg/s], 관 수위 L [m].
% 포트 (PC에서 확인): 관 LConn [AL A], RConn [L B].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 4, 201).

names = {'PF1', 'PF2'};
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
    if numel(out.tout) ~= 201
        error('기록이 %d줄이다. 201줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    header = cell(1, size(data, 2));
    header{1} = 't_s';
    for k = 2:size(data, 2)
        header{k} = sprintf('y%d', k - 1);
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_partially_filled_pipe_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
IL = 'fl_lib/Isothermal Liquid/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
    'air_fraction', '0'};
pipe = {'level_init', num(5), 'level_init_unit', 'm'};
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택, 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
    {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}, {}}
    {[IL 'Sources/Pressure Source (IL)'], {}, {'n0', 'nb'}, {'L1', 'R1'}, {'u1'}, [], {}, {}}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'a', 'n0'}, {'L1', 'R1'}, {}, 1, {'kg/s'}, {}}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'nb', 'b'}, {'L1', 'R1'}, {}, 2, {'kg/s'}, {}}
    {'SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/Partially Filled Pipe (IL)', pipe, {'a', 'b'}, ...
        {'L2', 'R2'}, {'u2'}, 3, {'m'}, {}}
    };
root = 'n0';

model = ['lib_fluid_systems_partially_filled_pipe_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(15000), ...
    'bias', num(30000), 'amplitude_unit', 'Pa', 'bias_unit', 'Pa', 'frequency_SI', '0.5', ...
    'frequency_SI_unit', 'Hz', 'phase', '0');
if strcmp(name, 'PF1')
    add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/u2'], 'constant', num(1), 'constant_unit', 'm');
else
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(0.5), ...
        'bias', '0', 'amplitude_unit', 'm', 'bias_unit', 'm', 'frequency_SI', '0.25', ...
        'frequency_SI_unit', 'Hz', 'phase', num(pi / 4));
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
set_param(model, 'StopTime', '4', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 4, 201)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all');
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
for other = reshape(setdiff(others, chosen), 1, [])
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
