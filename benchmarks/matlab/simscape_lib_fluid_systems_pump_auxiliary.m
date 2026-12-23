function model = simscape_lib_fluid_systems_pump_auxiliary(output_folder, name)
% 작업 503f (lib_fluid_systems): Swash Plate 시험 모델 S1, S2와 Valve Plate Orifice (IL) 시험 모델 V1, V2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_pump_auxiliary()          -> benchmarks/data/simscape_lib_fluid_systems_pump_auxiliary_*.csv
%       model = simscape_lib_fluid_systems_pump_auxiliary([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/pump_auxiliary_fixtures.jl과 같다.
%   S1, S2: 구동기 마디 a에 질량 2 kg, 스프링 2e4 N/m, 감쇠 50 N*s/m (바닥으로), 이상 힘 원천 200 + 100 sin(2πt) N.
%     사판 (A = a, P = p, S = s), 시작 구동기 변위 4 mm, 회전자 각 0. p에 스프링 1e5 N/m, 감쇠 300 N*s/m (바닥으로).
%     s는 이상 각속도 원천 100 + 20 sin(2πt) rad/s. S2는 actuator_arm 0.08, pitch_radius 0.03, h_offset 0.012, mu_visc 20.
%     출력: v_a, x_a, v_p, x_p, ω_s, θ_s (운동 센서, 위치는 0에서 시작).
%   V1, V2: 물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0. 지정 압력 저장조 n0 (2 MPa) → 유량 센서 → a → 오리피스 (A = a, B = b).
%     b: 체적실 1e-4 m^3 (시작 101325 Pa), 층류 누설 (d 6.3 mm, L 1 m) → 대기 저장조 n1. 회전각 = 경사 3 rad/s
%     (V2는 −0.7 rad에서 시작). V2는 piston_pitch_radius 0.04, orifice_diameter 0.006, press_angle 0.1, phase_angle 0.7,
%     area_leak 1e-8, smoothing_factor 0.2. 출력: ṁ (n0에서 a로) [kg/s], p_b [Pa].
% 포트 (PC 탐침에서 확인): 사판 LConn [A P], RConn [S]. 오리피스 LConn [G A], RConn [B].
%   각속도 원천은 토크 원천과 같은 꼴 LConn [구동 쪽], RConn [신호 S, 기준]이다 (R2026a에서 확인).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 2, 101).

names = {'S1', 'S2', 'V1', 'V2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_pump_auxiliary_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
TM = 'fl_lib/Mechanical/Translational Elements/';
TR = 'fl_lib/Mechanical/Rotational Elements/';
MS = 'fl_lib/Mechanical/Mechanical Sensors/';
MO = 'fl_lib/Mechanical/Mechanical Sources/';
IL = 'fl_lib/Isothermal Liquid/';
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1, R2), 입력 원천 이름, 출력 번호, 출력 단위, 시작값 목록}.
if name(1) == 'S'
    plate = {};
    if strcmp(name, 'S2')
        plate = {'actuator_arm', num(0.08), 'actuator_arm_unit', 'm', 'pitch_radius', num(0.03), 'pitch_radius_unit', 'm', ...
            'h_offset', num(0.012), 'h_offset_unit', 'm', 'mu_visc', num(20)};
    end
    plate_initials = {{{'rotor_angle'}, 0, 'rad'}, {{'actuator_displacement'}, 0.004, 'm'}};
    blocks = {
        {[MO 'Ideal Force Source'], {}, {'a', 'gt'}, {'L1', 'R2'}, {'u1'}, [], {}, {}}
        {[MO 'Ideal Angular Velocity Source'], {}, {'s', 'gr'}, {'L1', 'R2'}, {'u2'}, [], {}, {}}
        {[TM 'Mass'], {'mass', num(2), 'mass_unit', 'kg'}, {'a'}, {'X1'}, {}, [], {}, {}}
        {[TM 'Translational Spring'], {'spr_rate', num(2e4), 'spr_rate_unit', 'N/m'}, {'a', 'gt'}, {'X1', 'X2'}, {}, [], {}, ...
            {{{'x'}, 0, 'm'}}}
        {[TM 'Translational Damper'], {'D', num(50), 'D_unit', 'N/(m/s)'}, {'a', 'gt'}, {'X1', 'X2'}, {}, [], {}, {}}
        {'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Swash Plate', plate, {'a', 'p', 's'}, ...
            {'L1', 'L2', 'R1'}, {}, [], {}, plate_initials}
        {[TM 'Translational Spring'], {'spr_rate', num(1e5), 'spr_rate_unit', 'N/m'}, {'p', 'gt'}, {'X1', 'X2'}, {}, [], {}, ...
            {{{'x'}, 0, 'm'}}}
        {[TM 'Translational Damper'], {'D', num(300), 'D_unit', 'N/(m/s)'}, {'p', 'gt'}, {'X1', 'X2'}, {}, [], {}, {}}
        {[TM 'Mechanical Translational Reference'], {}, {'gt'}, {'X1'}, {}, [], {}, {}}
        {[TR 'Mechanical Rotational Reference'], {}, {'gr'}, {'X1'}, {}, [], {}, {}}
        {[MS 'Ideal Translational Motion Sensor'], {}, {'a', 'gt'}, {'X1', 'X2'}, {}, [1 2], {'m/s', 'm'}, {}}
        {[MS 'Ideal Translational Motion Sensor'], {}, {'p', 'gt'}, {'X1', 'X2'}, {}, [3 4], {'m/s', 'm'}, {}}
        {[MS 'Ideal Rotational Motion Sensor'], {}, {'s', 'gr'}, {'X1', 'X2'}, {}, [5 6], {'rad/s', 'rad'}, {}}
        };
    root = 'a';
else
    orifice = {};
    start_angle = 0;
    if strcmp(name, 'V2')
        orifice = {'piston_pitch_radius', num(0.04), 'piston_pitch_radius_unit', 'm', 'orifice_diameter', num(0.006), ...
            'orifice_diameter_unit', 'm', 'press_angle', num(0.1), 'press_angle_unit', 'rad', 'phase_angle', num(0.7), ...
            'phase_angle_unit', 'rad', 'area_leak', num(1e-8), 'area_leak_unit', 'm^2', 'smoothing_factor', num(0.2)};
        start_angle = -0.7;
    end
    properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), ...
        'air_fraction', '0'};
    supply = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2e6), ...
        'reservoir_pressure_unit', 'Pa'};
    blocks = {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], supply, {'n0'}, {'L1'}, {}, [], {}, {}}
        {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'a'}, {'L1', 'R1'}, {}, 1, {'kg/s'}, {}}
        {'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Valve Plate Orifice (IL)', orifice, ...
            {'a', 'b'}, {'L2', 'R1'}, {'u1'}, [], {}, {}}
        {[IL 'Elements/Constant Volume Chamber (IL)'], {'volume', num(1e-4), 'volume_unit', 'm^3'}, {'b'}, {'L1'}, {}, [], {}, ...
            {{{'p_I'}, 101325, 'Pa'}}}
        {[IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(6.3e-3), 'diameter_unit', 'm', 'length', num(1), ...
            'length_unit', 'm'}, {'b', 'n1'}, {'L1', 'R1'}, {}, [], {}, {}}
        {[IL 'Elements/Reservoir (IL)'], {}, {'n1'}, {'L1'}, {}, [], {}, {}}
        {[IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'b'}, ...
            {'L1'}, {}, 2, {'Pa'}, {}}
        };
    root = 'n0';
end

model = ['lib_fluid_systems_pump_auxiliary_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
if name(1) == 'S'
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(100), 'bias', num(200), ...
        'amplitude_unit', 'N', 'bias_unit', 'N', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(20), 'bias', num(100), ...
        'amplitude_unit', 'rad/s', 'bias_unit', 'rad/s', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
else
    % 회전각 경사: Simulink Ramp → Simulink-PS 변환기 (rad).
    add_block('simulink/Sources/Ramp', [model '/angle'], 'Slope', '3', 'Start', '0', 'InitialOutput', num(start_angle));
    add_block('nesl_utility/Simulink-PS Converter', [model '/u1'], 'Unit', 'rad');
    r = get_param([model '/angle'], 'PortHandles');
    c = get_param([model '/u1'], 'PortHandles');
    add_line(model, r.Outport(1), c.Inport(1), 'autorouting', 'on');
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
