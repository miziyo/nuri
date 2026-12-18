function model = simscape_lib_fluid_systems_tl_fittings(output_folder, build_only)
% 작업 500b (lib_fluid_systems): 열액체 이음 시험 모델 T1을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_tl_fittings()          -> benchmarks/data/simscape_lib_fluid_systems_tl_fittings_T1.csv
%       model = simscape_lib_fluid_systems_tl_fittings([], true) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/tl_fittings_fixtures.jl의 T1과 같다. 물성은 기본 물 표
% (benchmarks/data/thermal_liquid_water_iapws.csv, Nuri water_thermal_liquid()와 같은 값)를 Thermal Liquid Settings (TL)로 준다.
% 선택 매개변수 (열거형)는 숫자로 준다: Local Resistance (TL) 손실 1 일정, 2 표; Elbow (TL) 1 부드럽게 굽음, 2 꺾임;
%   Area Change (TL) 1 급격, 2 점진, 3 표. 숫자가 거부되면 실패 파일에 남으므로 열거형 이름으로 고친다.
% 풀이기: Simscape 국소 풀이기, 걸음 0.01 s, ResidualTolerance 1e-12. 출력 시각은 linspace(0, 1, 101).
% 출력: mdot [kg/s], Phi [W], p2 [Pa], T2 [K], p4, T4, p6, T6.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
[model, output_names] = build_model();
if nargin >= 2 && build_only
    return
end
out = sim(model, 'TimeOut', 300);
if numel(out.tout) ~= 101
    error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
end
data = [out.tout(:), out.yout];
file_id = fopen(fullfile(output_folder, 'simscape_lib_fluid_systems_tl_fittings_T1.csv'), 'w');
fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_names], ','));
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file_id);
close_system(model, 0);
end

function [model, output_names] = build_model()
num = @(value) num2str(value, 17);
F = 'SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/';
E = 'fl_lib/Thermal Liquid/Elements/';
N = 'fl_lib/Thermal Liquid/Sensors/';
U = 'fl_lib/Thermal Liquid/Utilities/';
re = {'Re_c', num(150)};
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 핸들, 입력 핸들 (없으면 ''), 출력 번호, 출력 핸들, 출력 단위}
% Elbow는 A와 B가 모두 왼쪽 포트 (L1, L2)다.
blocks = {
    {[U 'Thermal Liquid Settings (TL)'], water_settings(), {'n0'}, {'R1'}, '', [], {}, {}}
    {[E 'Reservoir (TL)'], {'pressure_input', 'true', 'reservoir_temperature', num(330), 'area', num(2e-4)}, {'n0'}, {'L1'}, 'R1', [], {}, {}}
    {[N 'Flow Rate Sensor (TL)'], {'energy_flow_measure', 'true'}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
    {[F 'Local Resistance (TL)'], [{'resistance_loss_spec', '1', 'loss_coeff_AB', num(2.5), 'loss_coeff_BA', num(1.2), ...
        'flow_area', num(2e-4)}, re], {'n1', 'n2'}, {'L1', 'R1'}, '', [], {}, {}}
    {[F 'Elbow (TL)'], [{'elbow_type', '1', 'diameter_elbow', num(0.016), 'angle_elbow', num(60)}, re], {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
    % Simscape는 S_A > S_B만 받는다. 확대 (n3 2e-4 -> n4 5e-4)는 A를 n4에 잇는다.
    {[F 'Area Change (TL)'], [{'loss_spec', '1', 'area_A', num(5e-4), 'area_B', num(2e-4)}, re], {'n4', 'n3'}, {'L1', 'R1'}, '', [], {}, {}}
    {[F 'Area Change (TL)'], [{'loss_spec', '2', 'area_A', num(5e-4), 'area_B', num(1.5e-4), 'cone_angle', num(60), ...
        'k_expansion', num(1.1), 'k_contraction', num(0.9)}, re], {'n4', 'n5'}, {'L1', 'R1'}, '', [], {}, {}}
    {[F 'Elbow (TL)'], [{'elbow_type', '2', 'diameter_elbow', num(0.014), 'angle_elbow', num(40)}, re], {'n5', 'n6'}, {'L1', 'L2'}, '', [], {}, {}}
    {[F 'Local Resistance (TL)'], [{'resistance_loss_spec', '2', 'flow_area', num(1.5e-4)}, re], {'n6', 'n7'}, {'L1', 'R1'}, '', [], {}, {}}
    {[E 'Reservoir (TL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2e5), ...
        'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(300), 'area', num(1.5e-4)}, {'n7'}, {'L1'}, '', [], {}, {}}
    {[N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
    {[N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n4'}, {'L1'}, '', [5 6], {'R1', 'R2'}, {'Pa', 'K'}}
    {[N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n6'}, {'L1'}, '', [7 8], {'R1', 'R2'}, {'Pa', 'K'}}
    };
output_names = {'mdot', 'Phi', 'p2', 'T2', 'p4', 'T4', 'p6', 'T6'};

model = 'lib_fluid_systems_tl_fittings_T1';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
nodes = containers.Map('KeyType', 'char', 'ValueType', 'double');
% T1에는 미분 상태가 없다. 흐름이 뒤집힐 때 온도가 330 K와 300 K 사이에서 뛰어 가변 걸음 풀이기가 멈춘다.
% 그래서 국소 풀이기 (걸음 0.01 s)로 출력 시각마다 대수식을 푼다. 대수식이라 시간 적분 오차는 없다.
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'on', ...
    'LocalSolverSampleTime', '0.01', 'ResidualTolerance', '1e-12');
solver = get_param([model '/Solver'], 'PortHandles');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(2.5e5), 'bias', num(3e5), ...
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
