function model = simscape_lib_fluid_systems_fluid_interfaces(output_folder, name)
% 작업 505 (lib_fluid_systems): 유체 망 인터페이스 시험 모델 I1–I5를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_fluid_interfaces()  -> benchmarks/data/simscape_lib_fluid_systems_fluid_interfaces_I1.csv … I5.csv
%       model = simscape_lib_fluid_systems_fluid_interfaces([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/fluid_interfaces_fixtures.jl의 I1–I5와 같다.
% 배치: 왼쪽 저장조 (일정 압력) -> 왼쪽 유량 센서 -> 인터페이스 -> (습공기면 수증기 유량 센서) -> 오른쪽 유량 저항
%   -> 오른쪽 저장조 (압력 입력 p_L + 200 + 1500 sin(2πt) Pa). 모든 포트 면적 0.01 m², 저항 Δp_nom 1000 Pa, ṁ_nom 0.1 kg/s.
% 물성: TL은 Nuri 기본 물 표 (섞인 공기 0.5 %), IL과 G는 물성 블록 없이 기본값,
%   2P는 two_phase_basic_models('P1')의 Two-Phase Fluid Properties (2P), MA는 moist_air_basic_models('P0')의 Moist Air Properties (MA).
% 인터페이스 포트 (PC 확인): 왼쪽 분야가 LConn 1, 오른쪽 분야가 RConn 1. 매개변수 이름은 PC의 대화 상자 이름 확인 결과다
%   (TL-IL: interface_domain_spec, temperature_spec, T_interface, area_TL; 나머지: area, humidity_spec, RH_interface, x_w_interface).
%   이름이나 포트가 틀리면 실패 파일에 남으므로 고친다.
% 풀이기: Simscape 국소 풀이기, 걸음 0.01 s, ResidualTolerance 1e-12 (미분 상태 없음). 출력 시각은 linspace(0, 1, 101).
% 습공기 유량 센서: 에너지 유량 출력을 끄면 수증기 유량 출력은 LConn 2다 (PC 확인).
% 출력: I1 mdot [kg/s], Phi [W], p_l [Pa], T_l [K]; I2, I3 mdot, Phi, p_r, T_r; I4, I5는 여기에 mdot_w [kg/s]를 더한다.

names = {'I1', 'I2', 'I3', 'I4', 'I5'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_fluid_interfaces_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, output_names] = build_model(name)
num = @(value) num2str(value, 17);
S = num(0.01);
I = 'SimscapeFluids_lib/Fluid Network Interfaces/';
TL = 'fl_lib/Thermal Liquid/';
IL = 'fl_lib/Isothermal Liquid/';
G = 'fl_lib/Gas/';
MA = 'fl_lib/Moist Air/';
TP = 'fl_lib/Two-Phase Fluid/';
resistance = {'delta_p_nominal', num(1000), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(0.1), ...
    'mdot_nominal_unit', 'kg/s', 'laminar_fraction', num(1e-3)};
specified = @(value) {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(value), ...
    'reservoir_pressure_unit', 'Pa'};
temperature = @(value) {'reservoir_temperature', num(value), 'reservoir_temperature_unit', 'K'};
two_phase_left = @(p, T) {[TP 'Elements/Reservoir (2P)'], {'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Specified', ...
    'pressure_atmospheric', 'false', 'reservoir_pressure', num(p), 'reservoir_pressure_unit', 'Pa', ...
    'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.Temperature', 'reservoir_temperature', num(T), ...
    'reservoir_temperature_unit', 'K', 'area_A', S, 'area_A_unit', 'm^2'}, {'l0'}, {'L1'}, '', [], {}, {}};
two_phase_sensor = {[TP 'Sensors/Flow Rate Sensor (2P)'], {}, {'l0', 'l'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}};
two_phase_properties = two_phase_basic_models('P1');
two_phase_properties = {[TP 'Utilities/Two-Phase Fluid Properties (2P)'], two_phase_properties.blocks{1}.params, ...
    {'l0'}, {'R1'}, '', [], {}, {}};
air_properties = moist_air_basic_models('P0');
air_properties = {[MA 'Utilities/Moist Air Properties (MA)'], air_properties.blocks{1}.params, {'r3'}, {'R1'}, '', [], {}, {}};
water_properties = @(node) {[TL 'Utilities/Thermal Liquid Settings (TL)'], water_settings(), {node}, {'R1'}, '', [], {}, {}};
air_right = @(T) {[MA 'Elements/Reservoir (MA)'], [{'pressure_input', 'true', ...
    'temperature_spec', 'foundation.enum.temperature_spec.specified'}, temperature(T), ...
    {'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'reservoir_x_w', num(0.005), ...
    'area_A', S, 'area_A_unit', 'm^2'}], {'r3'}, {'L1'}, 'R1', [], {}, {}};
air_tail = {
    {[MA 'Sensors/Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'r'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
    {[MA 'Sensors/Flow Rate Sensor (MA)'], {'mass_flow_measure', 'false', 'energy_flow_measure', 'false', ...
        'vapor_flow_measure', 'true'}, {'r', 'r2'}, {'L1', 'R1'}, '', 5, {'L2'}, {'kg/s'}}
    {[MA 'Elements/Flow Resistance (MA)'], [resistance, {'area', S, 'area_unit', 'm^2'}], {'r2', 'r3'}, {'L1', 'R1'}, '', [], {}, {}}
    };
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 핸들, 입력 핸들 (없으면 ''), 출력 번호, 출력 핸들, 출력 단위}
switch name
    case 'I1'
        left_Pa = 2e5;
        blocks = {
            water_properties('l0')
            {[TL 'Elements/Reservoir (TL)'], [specified(left_Pa), temperature(330), {'area', S}], {'l0'}, {'L1'}, '', [], {}, {}}
            {[TL 'Sensors/Flow Rate Sensor (TL)'], {'energy_flow_measure', 'true'}, {'l0', 'l'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[I 'Interface (TL-IL)'], {'T_interface', num(310), 'T_interface_unit', 'K', 'area_TL', S, 'area_TL_unit', 'm^2'}, ...
                {'l', 'r'}, {'L1', 'R1'}, '', [], {}, {}}
            {[IL 'Elements/Flow Resistance (IL)'], resistance, {'r', 'r3'}, {'L1', 'R1'}, '', [], {}, {}}
            {[IL 'Elements/Reservoir (IL)'], {'pressure_input', 'true'}, {'r3'}, {'L1'}, 'R1', [], {}, {}}
            {[TL 'Sensors/Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'l'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        output_names = {'mdot', 'Phi', 'p_l', 'T_l'};
    case 'I2'
        left_Pa = 3e5;
        blocks = {
            two_phase_properties
            two_phase_left(left_Pa, 340)
            two_phase_sensor
            {[I 'Interface (2P-TL)'], {'area', S, 'area_unit', 'm^2'}, {'l', 'r'}, {'L1', 'R1'}, '', [], {}, {}}
            water_properties('r3')
            {[TL 'Elements/Flow Resistance (TL)'], [resistance, {'area', S}], {'r', 'r3'}, {'L1', 'R1'}, '', [], {}, {}}
            {[TL 'Elements/Reservoir (TL)'], [{'pressure_input', 'true'}, temperature(320), {'area', S}], {'r3'}, {'L1'}, 'R1', [], {}, {}}
            {[TL 'Sensors/Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'r'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        output_names = {'mdot', 'Phi', 'p_r', 'T_r'};
    case 'I3'
        left_Pa = 2e5;
        blocks = {
            two_phase_properties
            two_phase_left(left_Pa, 440)
            two_phase_sensor
            {[I 'Interface (2P-G)'], {'area', S, 'area_unit', 'm^2'}, {'l', 'r'}, {'L1', 'R1'}, '', [], {}, {}}
            {[G 'Elements/Flow Resistance (G)'], [resistance, {'area', S, 'area_unit', 'm^2'}], {'r', 'r3'}, {'L1', 'R1'}, '', [], {}, {}}
            {[G 'Elements/Reservoir (G)'], [{'pressure_input', 'true'}, temperature(440), {'area_A', S, 'area_A_unit', 'm^2'}], ...
                {'r3'}, {'L1'}, 'R1', [], {}, {}}
            {[G 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'r'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        output_names = {'mdot', 'Phi', 'p_r', 'T_r'};
    case 'I4'
        left_Pa = 2e5;
        blocks = [{
            {[G 'Elements/Reservoir (G)'], [specified(left_Pa), temperature(320), {'area_A', S, 'area_A_unit', 'm^2'}], ...
                {'l0'}, {'L1'}, '', [], {}, {}}
            {[G 'Sensors/Flow Rate Sensor (G)'], {}, {'l0', 'l'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[I 'Interface (G-MA)'], {'area', S, 'area_unit', 'm^2', ...
                'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'RH_interface', num(0.5)}, {'l', 'r'}, {'L1', 'R1'}, '', [], {}, {}}
            air_properties
            air_right(300)
            }; air_tail];
        output_names = {'mdot', 'Phi', 'p_r', 'T_r', 'mdot_w'};
    case 'I5'
        left_Pa = 1.2e5;
        blocks = [{
            two_phase_properties
            two_phase_left(left_Pa, 420)
            two_phase_sensor
            {[I 'Interface (2P-MA)'], {'area', S, 'area_unit', 'm^2', ...
                'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'x_w_interface', num(0.02)}, {'l', 'r'}, {'L1', 'R1'}, '', [], {}, {}}
            air_properties
            air_right(410)
            }; air_tail];
        output_names = {'mdot', 'Phi', 'p_r', 'T_r', 'mdot_w'};
    otherwise
        error('unknown model %s', name);
end

model = ['lib_fluid_systems_fluid_interfaces_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(1500), 'bias', num(left_Pa + 200), ...
    'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:numel(output_names)
    add_block('simulink/Sinks/Out1', sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block, item{2}{:});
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
% 인터페이스가 두 분야를 이어 물리 망 하나가 되므로 풀이기 설정은 하나다.
% 모델에 미분 상태가 없다. 흐름이 뒤집힐 때 (I2는 t = 0.5213 s) 온도가 뛰어 ode15s가 멈춘다.
% 그래서 국소 풀이기 (걸음 0.01 s)로 출력 시각마다 대수식을 푼다. 대수식이라 시간 적분 오차는 없다.
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'on', ...
    'LocalSolverSampleTime', '0.01', 'ResidualTolerance', '1e-12');
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('l0'), 'autorouting', 'on');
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
