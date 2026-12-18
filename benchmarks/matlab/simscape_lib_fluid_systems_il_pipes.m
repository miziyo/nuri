function model = simscape_lib_fluid_systems_il_pipes(output_folder, name)
% 작업 501c, 501d (lib_fluid_systems): Fluids Pipe (IL) 시험 모델 P1 (강체 벽), P2 (유연 벽, EL 입력)를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_il_pipes()          -> benchmarks/data/simscape_lib_fluid_systems_il_pipes_P1.csv, P2.csv
%       model = simscape_lib_fluid_systems_il_pipes([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/il_pipes_fixtures.jl의 P1, P2와 같다.
% 이름이 틀리면 그 블록의 대화 상자 매개변수 이름 목록을 오류 문구에 넣고 멈춘다 (실패 파일에 남는다).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: P1 mdot_in [kg/s], mdot_mid [kg/s], p2 [Pa], p3 [Pa]; P2 mdot_in, mdot_out, p2.

names = {'P1', 'P2'};
headers = {{'t_s', 'mdot_in', 'mdot_mid', 'p2', 'p3'}, {'t_s', 'mdot_in', 'mdot_out', 'p2'}};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_il_pipes_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(headers{n}, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
F = 'SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/';
IL = 'fl_lib/Isothermal Liquid/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(2e7), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
% 이름과 열거 값은 PC의 대화 상자 목록 (2026-12-18)에서 가져왔다.
% cross_section_geometry: 원 1, 직사각형 3. pressure_loss_spec: 공칭 1, Haaland 2, 표 3.
% local_pressure_loss_spec: 등가 길이 1, 손실 계수 2. roughness_spec: 사용자 지정 5.
% pipe_wall_spec: 강체 1, 유연 2. vol_expansion_spec: 면적 1, 지름 2, 면적 표 3, 재료 4. material_behavior_spec: 다선형 2.
% Pipe (IL)에는 주변 압력 매개변수가 없다 (대기압 기준 게이지 압력).
haaland = {'pressure_loss_spec', '2', 'local_pressure_loss_spec', '1', 'length_add', num(1), 'length_add_unit', 'm', ...
    'roughness_spec', '5', 'roughness', num(2e-5), 'roughness_unit', 'm'};
% 관 1: Haaland, 등가 길이, 원 d 10 mm, 3분할, 높이 +1.5 m, 거칠기 20 µm (사용자 지정).
pipe1 = [{'num_segments', '3', 'pipe_length', num(5), 'pipe_length_unit', 'm', 'cross_section_geometry', '1', ...
    'pipe_diameter', num(0.01), 'pipe_diameter_unit', 'm', 'elevation_gain', num(1.5), 'elevation_gain_unit', 'm'}, haaland, ...
    {'dynamic_compressibility', 'true', 'inertia', 'false', 'p0', vec([3e5 2.5e5 2e5]), 'p0_unit', 'Pa'}];
% 관 2: 표 마찰 (기본 표), 손실 계수 1.5, 직사각형 12 × 8 mm, 2분할, 높이 −1 m.
pipe2 = {'num_segments', '2', 'pipe_length', num(3), 'pipe_length_unit', 'm', 'cross_section_geometry', '3', ...
    'pipe_width', num(0.012), 'pipe_width_unit', 'm', 'pipe_height', num(0.008), 'pipe_height_unit', 'm', ...
    'elevation_gain', num(-1), 'elevation_gain_unit', 'm', 'pressure_loss_spec', '3', 'local_pressure_loss_spec', '2', ...
    'loss_coefficient', num(1.5), 'dynamic_compressibility', 'true', 'inertia', 'false', 'p0', num(2e5), 'p0_unit', 'Pa'};
% 관 3: 공칭 압력 강하, 압축성 없음, 원 d 12 mm, 높이 +0.5 m.
pipe3 = {'num_segments', '1', 'pipe_length', num(2), 'pipe_length_unit', 'm', 'cross_section_geometry', '1', ...
    'pipe_diameter', num(0.012), 'pipe_diameter_unit', 'm', 'elevation_gain', num(0.5), 'elevation_gain_unit', 'm', ...
    'pressure_loss_spec', '1', 'mdot_nominal', vec([0.1 0.5]), 'mdot_nominal_unit', 'kg/s', ...
    'p_diff_nominal', vec([2e3 4.5e4]), 'p_diff_nominal_unit', 'Pa', 'dynamic_compressibility', 'false'};
% P2 관 1: 다선형 탄성 벽 (E 1 GPa, 벽 0.1 mm, 응력 [1 5] MPa, 변형 [0.001 0.02]), 2분할.
p2_pipe1 = [{'num_segments', '2', 'pipe_length', num(4), 'pipe_length_unit', 'm', 'cross_section_geometry', '1', ...
    'pipe_diameter', num(0.01), 'pipe_diameter_unit', 'm', 'elevation_gain', '0'}, haaland, ...
    {'dynamic_compressibility', 'true', 'inertia', 'false', ...
    'pipe_wall_spec', '2', 'vol_expansion_spec', '4', 'material_behavior_spec', '2', ...
    'wall_thickness', num(1e-4), 'wall_thickness_unit', 'm', 'elastic_modulus', num(1e9), 'elastic_modulus_unit', 'Pa', ...
    'poisson_ratio', num(0.3), 'stress_TLU', vec([1e6 5e6]), 'stress_TLU_unit', 'Pa', 'strain_TLU', vec([1e-3 0.02]), ...
    'wall_time_constant', num(0.02), 'wall_time_constant_unit', 's', 'p0', vec([3e5 2.5e5]), 'p0_unit', 'Pa'}];
% P2 관 2: 면적 표 벽, 1분할, 높이는 EL 입력.
p2_pipe2 = [{'num_segments', '1', 'pipe_length', num(3), 'pipe_length_unit', 'm', 'cross_section_geometry', '1', ...
    'pipe_diameter', num(0.012), 'pipe_diameter_unit', 'm', 'elevation_spec', '2'}, haaland, ...
    {'dynamic_compressibility', 'true', 'inertia', 'false', 'pipe_wall_spec', '2', 'vol_expansion_spec', '3', ...
    'static_pressure_TLU', vec([1e4 2e5 5e5]), 'static_pressure_TLU_unit', 'Pa', ...
    'area_pressure_gain_TLU', vec([1e-6 4e-6 1.5e-5]), 'area_pressure_gain_TLU_unit', 'm^2', ...
    'wall_time_constant', num(0.01), 'wall_time_constant_unit', 's', 'p0', num(2.2e5), 'p0_unit', 'Pa'}];
% 항목: {라이브러리 경로, 매개변수, 절점, 입력 번호 (0 없음), 출력 번호}
if strcmp(name, 'P2')
    blocks = {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, 0, []}
        {[IL 'Elements/Reservoir (IL)'], {'pressure_input', 'true'}, {'n0'}, 1, []}
        {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'n1'}, 0, 1}
        {[F 'Pipe (IL)'], p2_pipe1, {'n1', 'n2'}, 0, []}
        {[F 'Pipe (IL)'], p2_pipe2, {'n2', 'n3'}, 2, []}
        {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n3', 'n4'}, 0, 2}
        {[IL 'Elements/Reservoir (IL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure', num(2e5), 'reservoir_pressure_unit', 'Pa'}, {'n4'}, 0, []}
        {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n2'}, 0, 3}
        };
else
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, 0, []}
    {[IL 'Elements/Reservoir (IL)'], {'pressure_input', 'true'}, {'n0'}, 1, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'n1'}, 0, 1}
    {[F 'Pipe (IL)'], pipe1, {'n1', 'n2'}, 0, []}
    {[F 'Pipe (IL)'], pipe2, {'n2', 'n3'}, 0, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n3', 'n4'}, 0, 2}
    {[F 'Pipe (IL)'], pipe3, {'n4', 'n5'}, 0, []}
    {[IL 'Elements/Reservoir (IL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
        'reservoir_pressure', num(2e5), 'reservoir_pressure_unit', 'Pa'}, {'n5'}, 0, []}
    {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n2'}, 0, 3}
    {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n3'}, 0, 4}
    };
end

model = ['lib_fluid_systems_il_pipes_' name];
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
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(3e5), 'bias', num(4e5), ...
    'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
if strcmp(name, 'P2')
    % P2의 EL 입력: 0.5 sin(2πt) [m].
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u2'], 'amplitude', num(0.5), 'bias', '0', ...
        'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block);
    set_parameters(block, item{2});
    ports = get_param(block, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    if numel(item{3}) == 2
        conserving = [ports.LConn(1) ports.RConn(1)];
    else
        conserving = handles(1);
    end
    signals = setdiff(handles, conserving, 'stable');
    for j = 1:numel(item{3})
        nodes = connect_node(model, nodes, item{3}{j}, conserving(j));
    end
    if item{4} > 0
        source = get_param(sprintf('%s/u%d', model, item{4}), 'PortHandles');
        add_line(model, source.RConn(1), signals(1), 'autorouting', 'on');
        signals = signals(2:end);
    end
    for j = 1:numel(item{5})
        add_output(model, signals(j), item{5}(j));
    end
end
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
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
