function model = simscape_lib_fluid_systems_pipe_bends(output_folder, name)
% 작업 501 (lib_fluid_systems): 굽은 관 시험 모델 B1 (TL), B2 (G), B3 (MA)를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_pipe_bends()  -> benchmarks/data/simscape_lib_fluid_systems_pipe_bends_B1.csv, B2.csv, B3.csv
%       model = simscape_lib_fluid_systems_pipe_bends([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/pipe_bends_fixtures.jl의 B1, B2, B3과 같다.
% B1 물성은 기본 물 표 (thermal_liquid_water_iapws.csv)를 Thermal Liquid Settings (TL)로 준다. B2는 기본 공기다.
% B3의 습공기 물성은 moist_air_basic_models('P0')의 Moist Air Properties (MA) 매개변수를 쓴다.
% B3 시작 습도 이름 (humidity_spec, x_w0)은 추정이다. 미량 기체는 0으로 둔다 (Nuri에 없음).
% 매개변수 이름은 Pipe Bend (IL)과 같다고 보고 T0, p0을 더한다. 이름이 거부되면 실패 파일에 남으므로 고친다.
% 알려진 차이: 압축성 없는 굽은 관의 에너지 압력 상태 시작값이 Simscape는 (p_A + p_B)/2, Nuri는 p_nom이다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: mdot_in [kg/s], Phi_in [W], mdot_out [kg/s], p2 [Pa], T2 [K].

names = {'B1', 'B2', 'B3'};
if nargin >= 2 && ~isempty(name)
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    [model, output_names] = build_model(names{k});
    out = sim(model, 'TimeOut', 300);
    if numel(out.tout) ~= 101
        error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_pipe_bends_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, output_names] = build_model(name)
num = @(value) num2str(value, 17);
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 핸들, 입력 핸들 (없으면 ''), 출력 번호, 출력 핸들, 출력 단위}
% Pipe Bend는 A와 B가 모두 왼쪽 포트 (L1, L2)다.
switch name
    case 'B1'
        F = 'SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/';
        E = 'fl_lib/Thermal Liquid/Elements/';
        N = 'fl_lib/Thermal Liquid/Sensors/';
        U = 'fl_lib/Thermal Liquid/Utilities/';
        S = num(pi * 0.01^2 / 4);
        blocks = {
            {[U 'Thermal Liquid Settings (TL)'], water_settings(), {'n0'}, {'R1'}, '', [], {}, {}}
            {[E 'Reservoir (TL)'], {'pressure_input', 'true', 'reservoir_temperature', num(330), 'area', S}, {'n0'}, {'L1'}, 'R1', [], {}, {}}
            {[N 'Flow Rate Sensor (TL)'], {'energy_flow_measure', 'true'}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[F 'Pipe Bend (TL)'], {'diameter_bend', num(0.01), 'bend_radius', num(0.5), 'angle_bend', num(180), ...
                'elevation_gain', num(0.3), 'g', num(9.81), 'roughness', num(15e-6), 'dynamic_compressibility', 'false', ...
                'T0', num(300), 'T0_unit', 'K', 'p_nominal', num(2.5e5), 'p_nominal_unit', 'Pa', ...
                'T_nominal', num(300), 'T_nominal_unit', 'K'}, {'n1', 'n2'}, {'L1', 'L2'}, '', [], {}, {}}
            {[F 'Pipe Bend (TL)'], {'diameter_bend', num(0.008), 'bend_radius', num(0.3), 'angle_bend', num(90), ...
                'elevation_gain', num(-0.2), 'g', num(9.81), 'roughness', num(2e-5), 'dynamic_compressibility', 'false', ...
                'T0', num(310), 'T0_unit', 'K', 'p_nominal', num(2e5), 'p_nominal_unit', 'Pa', ...
                'T_nominal', num(310), 'T_nominal_unit', 'K'}, {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
            {[N 'Flow Rate Sensor (TL)'], {'energy_flow_measure', 'false'}, {'n3', 'n4'}, {'L1', 'R1'}, '', 3, {'R2'}, {'kg/s'}}
            {[E 'Reservoir (TL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(1.5e5), ...
                'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(300), 'area', S}, {'n4'}, {'L1'}, '', [], {}, {}}
            {[N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [4 5], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        input = {num(1e5), num(3e5)};
    case 'B2'
        F = 'SimscapeFluids_lib/Gas/Pipes & Fittings/';
        E = 'fl_lib/Gas/Elements/';
        N = 'fl_lib/Gas/Sensors/';
        S = num(pi * 0.01^2 / 4);
        blocks = {
            {[E 'Reservoir (G)'], {'pressure_input', 'true', 'reservoir_temperature', num(330), 'reservoir_temperature_unit', 'K', ...
                'area_A', S, 'area_A_unit', 'm^2'}, {'n0'}, {'L1'}, 'R1', [], {}, {}}
            {[N 'Flow Rate Sensor (G)'], {}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[F 'Pipe Bend (G)'], {'diameter_bend', num(0.01), 'bend_radius', num(0.5), 'angle_bend', num(180), ...
                'roughness', num(15e-6), 'dynamic_compressibility', 'true', 'p_init', num(1.2e5), 'p_init_unit', 'Pa', ...
                'T_init', num(300), 'T_init_unit', 'K'}, {'n1', 'n2'}, {'L1', 'L2'}, '', [], {}, {}}
            {[F 'Pipe Bend (G)'], {'diameter_bend', num(0.01), 'bend_radius', num(0.2), 'angle_bend', num(90), ...
                'roughness', num(15e-6), 'dynamic_compressibility', 'false', 'T_init', num(310), 'T_init_unit', 'K', ...
                'p_nominal', num(1.15e5), 'p_nominal_unit', 'Pa', 'T_nominal', num(310), 'T_nominal_unit', 'K'}, ...
                {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
            {[N 'Flow Rate Sensor (G)'], {}, {'n3', 'n4'}, {'L1', 'R1'}, '', 3, {'R2'}, {'kg/s'}}
            {[E 'Reservoir (G)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(1.1e5), ...
                'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(300), 'reservoir_temperature_unit', 'K', ...
                'area_A', S, 'area_A_unit', 'm^2'}, {'n4'}, {'L1'}, '', [], {}, {}}
            {[N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [4 5], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        input = {num(1.5e4), num(1.35e5)};
    case 'B3'
        F = 'SimscapeFluids_lib/Moist Air/Pipes & Fittings/';
        E = 'fl_lib/Moist Air/Elements/';
        N = 'fl_lib/Moist Air/Sensors/';
        U = 'fl_lib/Moist Air/Utilities/';
        S = num(pi * 0.01^2 / 4);
        reference_model = moist_air_basic_models('P0');
        humidity = {'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'reservoir_x_w', num(0.01)};
        initial = @(p0, T0, x0) {'p_init', num(p0), 'p_init_unit', 'Pa', 'T_init', num(T0), 'T_init_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'x_w_init', num(x0)};
        blocks = {
            {[U 'Moist Air Properties (MA)'], reference_model.blocks{1}.params, {'n0'}, {'R1'}, '', [], {}, {}}
            {[E 'Reservoir (MA)'], [{'pressure_input', 'true', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(330), 'reservoir_temperature_unit', 'K', 'area_A', S, 'area_A_unit', 'm^2'}, humidity], ...
                {'n0'}, {'L1'}, 'R1', [], {}, {}}
            {[N 'Flow Rate Sensor (MA)'], {'energy_flow_measure', 'true'}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[F 'Pipe Bend (MA)'], [{'diameter_bend', num(0.01), 'bend_radius', num(0.5), 'angle_bend', num(180), ...
                'roughness', num(15e-6)}, initial(1.2e5, 300, 0.005)], {'n1', 'n2'}, {'L1', 'L2'}, '', [], {}, {}}
            {[F 'Pipe Bend (MA)'], [{'diameter_bend', num(0.01), 'bend_radius', num(0.2), 'angle_bend', num(90), ...
                'roughness', num(15e-6)}, initial(1.15e5, 310, 0.008)], {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
            {[N 'Flow Rate Sensor (MA)'], {}, {'n3', 'n4'}, {'L1', 'R1'}, '', 3, {'R2'}, {'kg/s'}}
            {[E 'Reservoir (MA)'], [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(1.1e5), ...
                'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(300), 'reservoir_temperature_unit', 'K', 'area_A', S, 'area_A_unit', 'm^2'}, humidity], ...
                {'n4'}, {'L1'}, '', [], {}, {}}
            {[N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [4 5], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        input = {num(1.5e4), num(1.35e5)};
    otherwise
        error('unknown model %s', name);
end
output_names = {'mdot_in', 'Phi_in', 'mdot_out', 'p2', 'T2'};

model = ['lib_fluid_systems_pipe_bends_' name];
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
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', input{1}, 'bias', input{2}, ...
    'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:numel(output_names)
    add_block('simulink/Sinks/Out1', sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block);
    set_parameters(block, item{2});
    ports = get_param(block, 'PortHandles');
    for j = 1:numel(item{3})
        nodes = connect_node(model, nodes, item{3}{j}, handle_of(ports, item{4}{j}));
    end
    if ~isempty(item{5})
        source = get_param([model '/u1'], 'PortHandles');
        add_line(model, source.RConn(1), handle_of(ports, item{5}), 'autorouting', 'on');
    end
    for j = 1:numel(item{6})
        add_output(model, handle_of(ports, item{7}{j}), item{6}(j), item{8}{j});
    end
end
add_line(model, solver.RConn(1), nodes('n0'), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function params = water_settings()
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
    'k_TLU', m(shape(9)), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', m(0.005), ...
    'R_air', m(287), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', 'false', 'p_crit', m(3e6), 'p_crit_unit', 'Pa'};
end

function handle = handle_of(ports, label)
index = str2double(label(2:end));
if label(1) == 'L'
    handle = ports.LConn(index);
else
    handle = ports.RConn(index);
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
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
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
