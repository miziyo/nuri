function model = simscape_lib_fluid_systems_il_variable_machines(output_folder, name)
% 작업 503b (lib_fluid_systems): Variable-Displacement Pump (IL), Variable-Displacement Motor (IL) 시험 모델 V1, V2를
% Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_il_variable_machines()          -> benchmarks/data/simscape_lib_fluid_systems_il_variable_machines_V1.csv, V2.csv
%       model = simscape_lib_fluid_systems_il_variable_machines([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/il_variable_machines_fixtures.jl의 V1, V2와 같다.
% 다섯 손실 방식 (해석, 표 효율, 표 손실, 입력 효율, 입력 손실)을 한 모델에 한 회로씩 둔다.
% 매개변수 이름이 틀리면 그 블록의 대화 상자 매개변수 이름 목록을 오류 문구에 넣고 멈춘다.
% 포트 수가 예상과 다르면 블록 경로와 LConn, RConn 수를 오류 문구에 넣고 멈춘다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: V1 펌프마다 mdot_A [kg/s], 축 토크 [N*m]. V2 모터마다 mdot_A [kg/s], omega [rad/s], theta [rad].

names = {'V1', 'V2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_il_variable_machines_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
mat = @(values) ['[' strjoin(arrayfun(@(i) strjoin(arrayfun(@(v) num2str(v, 17), values(i, :), 'UniformOutput', false), ' '), ...
    1:size(values, 1), 'UniformOutput', false), '; ') ']'];
F = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/';
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
base_pressure = 3e6;
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
base = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(base_pressure), ...
    'reservoir_pressure_unit', 'Pa'};

% 표 (행: 압력 차 [Pa], 열: 각속도 [rad/s]). il_machines_fixtures.jl과 같다.
table_pressures = [5e5 2e6 5e6];
table_speeds = [10 50 100 300];
vol_eff = [0.97 0.975 0.98 0.985; 0.92 0.94 0.95 0.96; 0.85 0.88 0.9 0.93];
mech_eff = [0.9 0.92 0.93 0.92; 0.92 0.94 0.95 0.94; 0.93 0.95 0.96 0.95];
vol_loss = [2e-6 2.2e-6 2.5e-6 3e-6; 8e-6 9e-6 1e-5 1.2e-5; 2e-5 2.2e-5 2.5e-5 3e-5];
mech_loss = [0.1 0.12 0.15 0.2; 0.3 0.32 0.35 0.4; 0.6 0.65 0.7 0.8];
% 용량 쪽 [-30 -10 10 30] cm^3/rev마다 손실 배율 (1.2, 1.5, 1.4, 1.0). 효율은 1 - (1 - η) s, 손실은 값 × s.
table_displacements = [-30e-6 -10e-6 10e-6 30e-6] / (2 * pi);
scales = [1.2 1.5 1.4 1.0];
eff3 = @(table) ['cat(3, ' strjoin(arrayfun(@(s) mat(1 - (1 - table) * s), scales, 'UniformOutput', false), ', ') ')'];
loss3 = @(table) ['cat(3, ' strjoin(arrayfun(@(s) mat(table * s), scales, 'UniformOutput', false), ', ') ')'];

% 공통 매개변수: 용량 30 cm^3/rev, 공칭 1800 rpm, 10 MPa, 효율 0.92 / 0.88, 효율 한계 [1e-3, 1], 문턱 1 kPa, 100 rpm.
common = {'displacement_nominal', num(30e-6 / (2 * pi)), 'displacement_nominal_unit', 'm^3/rad', ...
    'displacement_threshold', num(0.1e-6 / (2 * pi)), 'displacement_threshold_unit', 'm^3/rad', ...
    'omega_nominal', num(1800), 'omega_nominal_unit', 'rpm', 'p_nominal', num(10), 'p_nominal_unit', 'MPa', ...
    'vol_eff_nominal', num(0.92), 'mech_eff_nominal', num(0.88), ...
    'vol_eff_min', num(1e-3), 'vol_eff_max', num(1), 'mech_eff_min', num(1e-3), 'mech_eff_max', num(1), ...
    'pressure_threshold', num(1e3), 'pressure_threshold_unit', 'Pa', 'omega_threshold', num(100), 'omega_threshold_unit', 'rpm'};
efficiency_tables = {'p_diff_eff_TLU', vec(table_pressures), 'p_diff_eff_TLU_unit', 'Pa', ...
    'omega_eff_TLU', vec(table_speeds), 'omega_eff_TLU_unit', 'rad/s', ...
    'displacement_eff_TLU', vec(table_displacements), 'displacement_eff_TLU_unit', 'm^3/rad', ...
    'vol_eff_TLU', eff3(vol_eff), 'mech_eff_TLU', eff3(mech_eff)};
loss_tables = {'p_diff_loss_TLU', vec(table_pressures), 'p_diff_loss_TLU_unit', 'Pa', ...
    'omega_loss_TLU', vec(table_speeds), 'omega_loss_TLU_unit', 'rad/s', ...
    'displacement_loss_TLU', vec(table_displacements), 'displacement_loss_TLU_unit', 'm^3/rad', ...
    'vol_loss_TLU', loss3(vol_loss), 'vol_loss_TLU_unit', 'm^3/s', 'mech_loss_TLU', loss3(mech_loss), 'mech_loss_TLU_unit', 'N*m'};
% 가변 용량 펌프와 모터는 같은 열거형을 쓴다 (PC에서 확인, 2026-12-23). 고정 용량 모터의 MotorLossSpec과 다르다.
prefix = 'fluids.isothermal_liquid.pumps_motors.enum.pump_motor_loss_spec.';
modes = {'analytical', 'table_efficiency', 'table_loss', 'input_efficiency', 'input_loss'};
variants = cell(1, 5);
for k = 1:5
    variants{k} = [{'leakage_friction_spec', [prefix modes{k}]}, common];
end
variants{1} = [variants{1}, {'no_load_torque', num(0.2), 'no_load_torque_unit', 'N*m'}];
variants{2} = [variants{2}, efficiency_tables];
variants{3} = [variants{3}, loss_tables];
% 입력 방식의 상수 입력: 효율 (0.9, 0.85), 손실 (2e-5 m^3/s, 0.3 N*m).
constants = {{}, {}, {}, {{num(0.9), '1'}, {num(0.85), '1'}}, {{num(2e-5), 'm^3/s'}, {num(0.3), 'N*m'}}};

% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 선택 (L1 = LConn(1), R2 = RConn(2)), 입력 원천 이름, 출력 번호}
% 보존 포트를 뺀 나머지 핸들을 [LConn RConn] 순으로 입력에, 그다음 출력에 쓴다.
% 포트 (PC에서 확인, 2026-12-18): 펌프 LConn1 B, RConn1 R, RConn2 C, RConn3 A. 모터 LConn1 A, RConn1 R, RConn2 C, RConn3 B.
% 입력 효율/손실 방식에서는 왼쪽 면의 입력이 LConn 앞에 온다: 펌프 LConn [EV EM B] 또는 [LV LM B],
% 모터 LConn [EV EM A] 또는 [LV LM A] (포트 위치와 .ssc 선언 순서로 확인, 2026-12-18).
% 각속도 원천 LConn1 R, RConn1 S, RConn2 C. 토크 센서 LConn1 R, RConn1 C, RConn2 T.
% 유체 물성 블록 RConn1. 유량 센서 LConn1 A, RConn1 B, RConn2 M. 운동 센서 LConn1 R, RConn [C W A].
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], base, {'n0'}, {'L1'}, {}, []}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    };
if strcmp(name, 'V2')
    blocks{end + 1} = {[IL 'Elements/Reservoir (IL)'], {'pressure_input', 'true'}, {'hp'}, {'L1'}, {'u1'}, []};
end
output = 0;
for k = 1:5
    % 입력 순서: 용량 D (원천 d) 다음에 손실 입력. LConn은 [D 보존] 또는 [D EV EM 보존], [D LV LM 보존]이다
    % (PC에서 Simscape 로그의 포트 이름별 값으로 확인, 2026-12-23). RConn은 고정 용량 블록과 같다.
    inputs = [{'d'}, arrayfun(@(n) sprintf('c%d_%d', k, n), 1:numel(constants{k}), 'UniformOutput', false)];
    a = sprintf('a%d', k);
    r = sprintf('r%d', k);
    % 가변 용량 블록: 왼쪽 면에 입력 포트가 있으면 보존 포트 (펌프 B, 모터 A)는 LConn의 마지막이다 (확인).
    top_port = 'Lend';
    if strcmp(name, 'V2')
        blocks{end + 1} = {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'hp', a}, {'L1', 'R1'}, {}, output + 1};
        blocks{end + 1} = {[F 'Variable-Displacement Motor (IL)'], variants{k}, {a, 'n0', r, 'gr'}, {top_port, 'R3', 'R1', 'R2'}, inputs, []};
        blocks{end + 1} = {[ME 'Rotational Elements/Inertia'], {'inertia', num(1e-3), 'inertia_unit', 'kg*m^2'}, {r}, {'L1'}, {}, []};
        blocks{end + 1} = {[ME 'Rotational Elements/Rotational Damper'], {'D', num(0.05)}, {r, 'gr'}, {'L1', 'R1'}, {}, []};
        blocks{end + 1} = {[ME 'Mechanical Sensors/Ideal Rotational Motion Sensor'], {}, {r, 'gr'}, {'L1', 'R1'}, {}, ...
            [output + 2, output + 3]};
        output = output + 3;
    else
        s = sprintf('s%d', k);
        b = sprintf('b%d', k);
        blocks{end + 1} = {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', a}, {'L1', 'R1'}, {}, output + 1};
        blocks{end + 1} = {[ME 'Mechanical Sources/Ideal Angular Velocity Source'], {}, {s, 'gr'}, {'L1', 'R2'}, {'u1'}, []};
        blocks{end + 1} = {[ME 'Mechanical Sensors/Ideal Torque Sensor'], {}, {s, r}, {'L1', 'R1'}, {}, output + 2};
        blocks{end + 1} = {[F 'Variable-Displacement Pump (IL)'], variants{k}, {a, b, r, 'gr'}, {'R3', top_port, 'R1', 'R2'}, inputs, []};
        blocks{end + 1} = {[IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(3e-3), 'diameter_unit', 'm', ...
            'length', num(0.5), 'length_unit', 'm'}, {b, 'n0'}, {'L1', 'R1'}, {}, []};
        output = output + 2;
    end
end

model = ['lib_fluid_systems_il_variable_machines_' name];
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
if strcmp(name, 'V2')
    % M2 입구 압력: 2.5e6 sin(2πt) + 3e6 [Pa].
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(2.5e6), 'bias', num(3e6), ...
        'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
else
    % M1 축 각속도: 150 sin(2πt) + 60 [rad/s].
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(150), 'bias', num(60), ...
        'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
end
% 용량 D(t) = 0.8 D_nom cos(1.5πt) + 0.2 D_nom [m^3/rad], D_nom = 30 cm^3/rev.
% 단위를 반드시 준다. 단위가 없는 신호는 블록이 cm^3/rev로 읽어 용량이 거의 0이 된다 (PC에서 확인, 2026-12-23).
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/d'], 'amplitude', num(0.8 * 30e-6 / (2 * pi)), ...
    'amplitude_unit', 'm^3/rad', 'bias', num(0.2 * 30e-6 / (2 * pi)), 'bias_unit', 'm^3/rad', 'frequency_SI', '0.75', 'frequency_SI_unit', 'Hz', 'phase', num(pi / 2));
for k = 1:5
    for n = 1:numel(constants{k})
        add_block('fl_lib/Physical Signals/Sources/PS Constant', sprintf('%s/c%d_%d', model, k, n), ...
            'constant', constants{k}{n}{1}, 'constant_unit', constants{k}{n}{2});
    end
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block);
    set_parameters(block, item{2});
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
        source = get_param([model '/' item{5}{j}], 'PortHandles');
        add_line(model, source.RConn(1), signals(j), 'autorouting', 'on');
    end
    signals = signals(numel(item{5}) + 1:end);
    for j = 1:numel(item{6})
        add_output(model, signals(j), item{6}(j));
    end
end
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function handle = select_port(block, ports, selector)
% 'L2'는 LConn(2), 'R3'은 RConn(3)이다.
if selector(1) == 'L'
    group = ports.LConn;
else
    group = ports.RConn;
end
% 'Lend'는 LConn의 마지막이다.
if strcmp(selector(2:end), 'end')
    index = numel(group);
else
    index = str2double(selector(2:end));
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
