function model = simscape_lib_fluid_systems_il_accumulators(output_folder, name)
% 작업 504 (lib_fluid_systems): Gas-Charged Accumulator (IL), Spring-Loaded Accumulator (IL), Tank (IL)
% 시험 모델 A1, T1을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_il_accumulators()          -> benchmarks/data/simscape_lib_fluid_systems_il_accumulators_A1.csv, T1.csv
%       model = simscape_lib_fluid_systems_il_accumulators([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/il_accumulators_fixtures.jl의 A1, T1과 같다.
% 매개변수 이름이 틀리면 그 블록의 대화 상자 매개변수 이름 목록을 오류 문구에 넣고 멈춘다.
% 포트 수가 예상과 다르면 블록 경로와 LConn, RConn 수를 오류 문구에 넣고 멈춘다.
% R2026a 블록에서 확인: Tank (IL) 포트는 LConn [A (B) V L (P)], 열거형 숫자는 pressure_spec 1 대기압, 2 지정, 3 입력;
%   volume_spec 1 단면적 일정, 2 표. 시작값 변수는 축압기 p_I, 탱크 volume이다. 두 블록 모두 다른 시작값 변수
%   (liquid_volume, level)의 기본 우선순위가 High라서 None으로 내려야 원하는 시작값이 적용된다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: A1 축압기마다 mdot [kg/s], p_a [Pa]. T1 탱크마다 V [m^3], L [m], 출구 mdot [kg/s], p_t [Pa].

names = {'A1', 'T1'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_il_accumulators_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
F = 'SimscapeFluids_lib/Isothermal Liquid/Tanks & Accumulators/';
IL = 'fl_lib/Isothermal Liquid/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
specified = @(p) {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p), ...
    'reservoir_pressure_unit', 'Pa'};

% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1 = LConn(1), R2 = RConn(2), X1 = [LConn RConn](1)),
%        입력 원천 이름, 출력 번호, 시작값 {후보 변수 이름, 값, 단위}}
% 보존 포트를 뺀 나머지 핸들을 [LConn RConn] 순으로 입력에, 그다음 출력에 쓴다.
% 유체 물성 블록 RConn1. 유량 센서 LConn1 A, RConn1 B, RConn2 M. 압력 센서 (절대) LConn1 A, RConn1 P.
blocks = {};
roots = {};
output = 0;
if strcmp(name, 'A1')
    % 입구 압력 1.5e6 sin(2πt) + 2e6 [Pa]. 축압기는 블록 기본값, 시작 압력 2 MPa.
    roots = {'hp'};
    blocks{end + 1} = {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'hp'}, {'R1'}, {}, [], {}};
    blocks{end + 1} = {[IL 'Elements/Reservoir (IL)'], {'pressure_input', 'true'}, {'hp'}, {'L1'}, {'u1'}, [], {}};
    kinds = {'Gas-Charged Accumulator (IL)', 'Gas-Charged Accumulator (IL)', 'Spring-Loaded Accumulator (IL)', ...
        'Spring-Loaded Accumulator (IL)'};
    compressibility = {'true', 'false', 'true', 'false'};
    for k = 1:4
        m = sprintf('m%d', k);
        a = sprintf('a%d', k);
        blocks{end + 1} = {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'hp', m}, {'L1', 'R1'}, {}, output + 1, {}};
        blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(1e-2), 'diameter_unit', 'm', ...
            'length', num(0.5), 'length_unit', 'm'}, {m, a}, {'L1', 'R1'}, {}, [], {}};
        blocks{end + 1} = {[F kinds{k}], {'dynamic_compressibility', compressibility{k}}, {a}, {'X1'}, {}, [], ...
            {{'p_I', 'p_liquid', 'p'}, 2e6, 'Pa'}};
        blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {a}, {'L1'}, {}, output + 2, {}};
        output = output + 2;
    end
else
    % 탱크 1: 대기압, 단면적 1e-3 m^2, 입구 A (0.1 m, 1e-3 m^2, 유입 원천), B (0.05 m, 1e-3 m^2, 출구), V(0) 1e-3.
    % 탱크 2: 지정 2e5 Pa, 표 (L [0 0.8 2] m, V [0 6e-4 2e-3] m^3), 입구 A (0.1 m, 1e-3 m^2), V(0) 1.5e-3.
    % 탱크 3: 입력 압력 5e4 sin(2πt) + 1.5e5 [Pa], 단면적 2e-3 m^2, 입구 A (0 m, 5e-4 m^2), V(0) 1e-3.
    % 탱크 3은 액체 높이가 입구 높이 0 아래로 내려간다. 명세 504처럼 높이 검사 (level_check)를 끈다. 식은 바뀌지 않는다.
    % 출구마다 유량 센서 → 층류 누설 (d 1.5e-2 m, L 0.5 m) → 저장조 (대기압, 2e5, 1.5e5 Pa).
    roots = {'n0', 't2', 't3'};
    no_check = {'level_check', 'simscape.enum.assert.action.none'};
    leakage = {'diameter', num(1.5e-2), 'diameter_unit', 'm', 'length', num(0.5), 'length_unit', 'm'};
    blocks{end + 1} = {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}};
    blocks{end + 1} = {[IL 'Elements/Reservoir (IL)'], {}, {'n0'}, {'L1'}, {}, [], {}};
    blocks{end + 1} = {[IL 'Sources/Flow Rate Source (IL)'], {}, {'n0', 's1'}, {'L1', 'R1'}, {'u1'}, [], {}};
    tanks = {
        {{'num_inlet', '2', 'pressure_spec', '1', 'volume_spec', '1', 'tank_area', num(1e-3), 'tank_area_unit', 'm^2', ...
            'inlet_height_AB', vec([0.1 0.05]), 'inlet_height_AB_unit', 'm', 'inlet_area_AB', vec([1e-3 1e-3]), ...
            'inlet_area_AB_unit', 'm^2', 'g', num(9.81)}, {'s1', 't1'}, {'X1', 'X2'}, {}, 1e-3, ...
            {'outlet', {}}}
        {{'num_inlet', '1', 'pressure_spec', '2', 'tank_pressure', num(2e5), 'tank_pressure_unit', 'Pa', ...
            'volume_spec', '2', 'level_TLU', vec([0 0.8 2]), 'level_TLU_unit', 'm', 'volume_TLU', vec([0 6e-4 2e-3]), ...
            'volume_TLU_unit', 'm^3', 'inlet_height_A', num(0.1), 'inlet_height_A_unit', 'm', ...
            'inlet_area_A', num(1e-3), 'inlet_area_A_unit', 'm^2', 'g', num(9.81)}, {'t2'}, {'X1'}, {}, 1.5e-3, ...
            {'outlet', specified(2e5)}}
        {{'num_inlet', '1', 'pressure_spec', '3', 'volume_spec', '1', 'tank_area', num(2e-3), 'tank_area_unit', 'm^2', ...
            'inlet_height_A', num(0), 'inlet_height_A_unit', 'm', 'inlet_area_A', num(5e-4), 'inlet_area_A_unit', 'm^2', ...
            'g', num(9.81)}, {'t3'}, {'X1'}, {'u2'}, 1e-3, {'outlet', specified(1.5e5)}}
        };
    for k = 1:3
        tank = tanks{k};
        t = sprintf('t%d', k);
        l = sprintf('l%d', k);
        r = sprintf('r%d', k);
        if k > 1
            blocks{end + 1} = {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {t}, {'R1'}, {}, [], {}};
        end
        blocks{end + 1} = {[F 'Tank (IL)'], [tank{1}, no_check], tank{2}, tank{3}, tank{4}, [output + 1, output + 2], ...
            {{'V_liquid', 'volume', 'V', 'liquid_volume', 'V_L'}, tank{5}, 'm^3'}};
        blocks{end + 1} = {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {t, l}, {'L1', 'R1'}, {}, output + 3, {}};
        blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], leakage, {l, r}, {'L1', 'R1'}, {}, [], {}};
        blocks{end + 1} = {[IL 'Elements/Reservoir (IL)'], tank{6}{2}, {r}, {'L1'}, {}, [], {}};
        blocks{end + 1} = {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {t}, {'L1'}, {}, output + 4, {}};
        output = output + 4;
    end
end

model = ['lib_fluid_systems_il_accumulators_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
if strcmp(name, 'A1')
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(1.5e6), 'bias', num(2e6), ...
        'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
else
    % 유입 질량 유량 0.5 sin(2πt) + 1 [kg/s], 탱크 3 압력 5e4 sin(2πt) + 1.5e5 [Pa].
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(0.5), 'bias', num(1), ...
        'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
    % 탱크 입력 P는 단위 없는 신호를 MPa로 읽으므로 단위 Pa를 반드시 준다.
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(5e4), 'bias', num(1.5e5), ...
        'amplitude_unit', 'Pa', 'bias_unit', 'Pa', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block);
    set_parameters(block, item{2});
    if ~isempty(item{7})
        set_initial(block, item{7}{1}, item{7}{2}, item{7}{3});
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
    if ~isempty(item{5}) && endsWith(item{1}, 'Tank (IL)')
        % 탱크의 입력 P는 출력 V, L 뒤에 온다. 입력을 앞으로 옮긴다.
        signals = signals([end, 1:end - 1]);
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
        add_output(model, signals(j), item{6}(j));
    end
end
% 물리 회로망마다 풀이기 설정 블록 하나.
for k = 1:numel(roots)
    solver_block = sprintf('%s/Solver%d', model, k);
    add_block('nesl_utility/Solver Configuration', solver_block);
    solver = get_param(solver_block, 'PortHandles');
    add_line(model, solver.RConn(1), nodes(roots{k}), 'autorouting', 'on');
end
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

function set_initial(block, candidates, value, unit)
% 시작값 변수 후보를 차례로 시도해 높은 우선순위로 정한다. 나머지 시작값 변수는 우선순위를 None으로 내린다.
names = fieldnames(get_param(block, 'DialogParameters'));
for k = 1:numel(candidates)
    if any(strcmp(names, [candidates{k} '_specify']))
        set_param(block, [candidates{k} '_specify'], 'on', [candidates{k} '_priority'], 'High', ...
            candidates{k}, num2str(value, 17), [candidates{k} '_unit'], unit);
        others = erase(names(endsWith(names, '_priority')), '_priority');
        for other = setdiff(others, candidates(k))'
            set_param(block, [other{1} '_specify'], 'on', [other{1} '_priority'], 'None');
        end
        return
    end
end
specify = names(endsWith(names, '_specify'));
error('%s: 시작값 변수 후보 %s가 없다. _specify 매개변수: %s', get_param(block, 'ReferenceBlock'), ...
    strjoin(candidates, ', '), strjoin(specify', ', '));
end

function nodes = connect_node(model, nodes, key, handle)
if isKey(nodes, key)
    add_line(model, nodes(key), handle, 'autorouting', 'on');
else
    nodes(key) = handle;
end
end

function add_output(model, handle, index)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
