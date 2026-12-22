function model = simscape_lib_fluid_systems_tl_pipe_options(output_folder, name)
% 작업 501j (lib_fluid_systems): Fluids Pipe (TL)의 선택지 시험 모델 J1, J2, J3을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_tl_pipe_options()          -> benchmarks/data/simscape_lib_fluid_systems_tl_pipe_options_J*.csv
%       model = simscape_lib_fluid_systems_tl_pipe_options([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/tl_pipe_options_fixtures.jl과 같다.
%   저장조 (3e5 Pa, 320 K, 포트 1e-4 m^2) -> Pipe (TL) (열 포트는 잇지 않음) -> 유량 센서 -> 입력 압력 저장조 (320 K).
%   출구 압력 1.5e5 sin(2*pi*t) + 2e5 Pa. 물 표 물성, 섞인 공기 0.
%   관: 사용자 지정 단면 S 1e-4 m^2, D_h 0.0113 m, 길이 10 m, 거칠기 5e-5 m, 시작 2.5e5 Pa, 320 K.
%   J1: 분할 2, 높이 +3 m, 공칭 마찰 (mdot [0.05 0.2] kg/s, dp [5e3 6e4] Pa).
%   J2: 분할 3, 높이 -2 m, Haaland, 국부 손실 계수 1.5.
%   J3: 분할 2, 높이 +1 m, 표 마찰 (기본 표).
%   Haaland·공칭의 국부 저항은 등가 길이 1 m (J2 빼고).
% 출력: y1 = 질량 유량 [kg/s], y2 = 첫 분할과 둘째 분할 사이 경계의 압력 [Pa] (simlog에서 읽는다).
%   Nuri는 관 안 마디 pipe/s1의 압력이다. simlog 변수 이름을 모르므로 관 블록의 simlog 목록을
%   local/ssc/lib_fluid_systems_tl_pipe_options_simlog.txt에 쓴다 (커밋하지 않는다). 후보가 없으면 그 목록을 오류 문구에 넣는다.
% 열거 이름 (PressureLossSpec.Nominal, Tabulated, LocalLossSpec.LossCoefficient), 높이·공칭 매개변수 이름은 추정이다.
% 매개변수 이름이 틀리면 대화 상자 매개변수 이름 목록을 오류 문구에 넣고 멈춘다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).

names = {'J1', 'J2', 'J3'};
if nargin >= 2 && ~isempty(name)
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for n = 1:numel(names)
    model = build_model(names{n});
    out = sim(model, 'TimeOut', 900);
    if numel(out.tout) ~= 101
        error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    boundary = boundary_pressure(out, n == 1);
    data = [out.tout(:), out.yout(:, 1), boundary(:)];
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_tl_pipe_options_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', 't_s,mdot,p_s1');
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
E = 'fl_lib/Thermal Liquid/Elements/';
N = 'fl_lib/Thermal Liquid/Sensors/';
U = 'fl_lib/Thermal Liquid/Utilities/';
enum_prefix = 'fluids.thermal_liquid.pipes_fittings.enum.';
inlet = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(3e5), ...
    'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(320), 'area', num(1e-4)};
outlet = {'pressure_input', 'true', 'reservoir_temperature', num(320), 'area', num(1e-4)};
pipe = {'pipe_length', num(10), 'pipe_length_unit', 'm', ...
    'cross_section_geometry', [enum_prefix 'CrossSectionGeometry.Custom'], ...
    'area', num(1e-4), 'area_unit', 'm^2', 'Dh', num(0.0113), 'Dh_unit', 'm', ...
    'roughness_spec', [enum_prefix 'RoughnessSpec.Custom'], 'roughness', num(5e-5), 'roughness_unit', 'm', ...
    'dynamic_compressibility', 'true', 'inertia', 'false', ...
    'p0_vec', num(2.5e5), 'p0_vec_unit', 'Pa', 'T0_vec', num(320), 'T0_vec_unit', 'K'};
switch name
    case 'J1'
        options = {'num_segments', '2', 'elevation_gain', num(3), 'elevation_gain_unit', 'm', ...
            'pressure_loss_spec', [enum_prefix 'PressureLossSpec.Nominal'], ...
            'mdot_nominal', vec([0.05 0.2]), 'mdot_nominal_unit', 'kg/s', ...
            'p_diff_nominal', vec([5e3 6e4]), 'p_diff_nominal_unit', 'Pa'};
    case 'J2'
        options = {'num_segments', '3', 'elevation_gain', num(-2), 'elevation_gain_unit', 'm', ...
            'pressure_loss_spec', [enum_prefix 'PressureLossSpec.Haaland'], ...
            'local_pressure_loss_spec', [enum_prefix 'LocalLossSpec.LossCoefficient'], 'loss_coefficient', num(1.5)};
    case 'J3'
        options = {'num_segments', '2', 'elevation_gain', num(1), 'elevation_gain_unit', 'm', ...
            'pressure_loss_spec', [enum_prefix 'PressureLossSpec.Tabulated']};
    otherwise
        error('모델 %s가 없다.', name);
end
if ~strcmp(name, 'J2') && ~strcmp(name, 'J3')
    options = [options, {'local_pressure_loss_spec', [enum_prefix 'LocalLossSpec.AggregateLength'], ...
        'length_add', num(1), 'length_add_unit', 'm'}];
end

model = ['lib_fluid_systems_tl_pipe_options_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(1.5e5), 'bias', num(2e5), ...
    'amplitude_unit', 'Pa', 'bias_unit', 'Pa', 'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block('simulink/Sinks/Out1', [model '/y1'], 'Port', '1');

add_block([U 'Thermal Liquid Settings (TL)'], [model '/settings']);
set_parameters([model '/settings'], water_settings(0));
add_block([E 'Reservoir (TL)'], [model '/inlet']);
set_parameters([model '/inlet'], inlet);
add_block('SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Pipe (TL)', [model '/pipe']);
set_parameters([model '/pipe'], [pipe, options]);
add_block([N 'Flow Rate Sensor (TL)'], [model '/flow_sensor']);
set_parameters([model '/flow_sensor'], {'energy_flow_measure', 'false'});
add_block([E 'Reservoir (TL)'], [model '/outlet']);
set_parameters([model '/outlet'], outlet);

settings = get_param([model '/settings'], 'PortHandles');
inlet_ports = get_param([model '/inlet'], 'PortHandles');
pipe_ports = get_param([model '/pipe'], 'PortHandles');
sensor = get_param([model '/flow_sensor'], 'PortHandles');
outlet_ports = get_param([model '/outlet'], 'PortHandles');
source = get_param([model '/u1'], 'PortHandles');
% Pipe (TL): A = LConn1, B = RConn1, H는 나머지 하나 (잇지 않음, 단열).
if numel([pipe_ports.LConn pipe_ports.RConn]) ~= 3
    error('Pipe (TL): 포트가 %d개다 (LConn %d, RConn %d). A, B, H 세 개를 예상했다.', ...
        numel([pipe_ports.LConn pipe_ports.RConn]), numel(pipe_ports.LConn), numel(pipe_ports.RConn));
end
add_line(model, settings.RConn(1), inlet_ports.LConn(1), 'autorouting', 'on');
add_line(model, inlet_ports.LConn(1), pipe_ports.LConn(1), 'autorouting', 'on');
add_line(model, solver.RConn(1), inlet_ports.LConn(1), 'autorouting', 'on');
add_line(model, pipe_ports.RConn(1), sensor.LConn(1), 'autorouting', 'on');
add_line(model, sensor.RConn(1), outlet_ports.LConn(1), 'autorouting', 'on');
% 입력 압력 저장조: 보존 포트 LConn1, 압력 신호는 나머지 포트.
outlet_handles = [outlet_ports.LConn outlet_ports.RConn];
signal = setdiff(outlet_handles, outlet_ports.LConn(1), 'stable');
add_line(model, source.RConn(1), signal(1), 'autorouting', 'on');
% 유량 센서 (TL): LConn1 A, RConn1 B, RConn2 M.
add_output(model, sensor.RConn(2), 1, 'kg/s');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog');
end

function values = boundary_pressure(out, write_list)
% 관 블록 simlog에서 첫 분할 경계 압력을 출력 시각 101개에 맞춰 읽는다.
pipe_log = out.simlog.pipe;
listing = evalc('print(pipe_log)');
if write_list
    folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc');
    if ~exist(folder, 'dir')
        mkdir(folder);
    end
    file_id = fopen(fullfile(folder, 'lib_fluid_systems_tl_pipe_options_simlog.txt'), 'w');
    fprintf(file_id, '%s', listing);
    fclose(file_id);
end
% 후보: 분할 경계 절점 배열의 첫 값. 이름은 추정이다.
candidates = {{'p_boundary'}, {'p_B_vec'}, {'pipe_segment', 'B', 'p'}};
for k = 1:numel(candidates)
    node = pipe_log;
    found = true;
    for j = 1:numel(candidates{k})
        if ~hasChild(node, candidates{k}{j})
            found = false;
            break
        end
        node = node.child(candidates{k}{j});
    end
    if found
        series = node.series;
        all_values = series.values('Pa');
        values = interp1(series.time, all_values(:, 1), out.tout, 'linear');
        return
    end
end
error('Pipe (TL) simlog에서 분할 경계 압력을 찾지 못했다. 목록:\n%s', listing);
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

function add_output(model, handle, index, unit)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', unit);
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
