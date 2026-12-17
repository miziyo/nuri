function model = simscape_lib_fluid_systems_gas_moist_air_fittings(output_folder, name)
% 작업 500c (lib_fluid_systems): 기체·습공기 이음 시험 모델 G1, M1을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_gas_moist_air_fittings()  -> benchmarks/data/simscape_lib_fluid_systems_gas_moist_air_fittings_G1.csv, M1.csv
%       model = simscape_lib_fluid_systems_gas_moist_air_fittings([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/gas_moist_air_fittings_fixtures.jl의 G1, M1과 같다.
% G1은 기본 공기 (Gas Properties 블록 없음)다. M1의 습공기 물성은 moist_air_basic_models('P0')의 Moist Air Properties (MA) 매개변수를 쓴다.
% 선택 매개변수 (열거형)는 숫자로 준다: Local Resistance (MA) 손실 1 일정, 2 표; Elbow 1 부드럽게 굽음, 2 꺾임.
%   숫자가 거부되면 실패 파일에 남으므로 열거형 이름으로 고친다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).
% 출력: G1 mdot [kg/s], Phi [W], p2 [Pa], T2 [K]; M1은 여기에 p3, T3를 더한다.

names = {'G1', 'M1'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_gas_moist_air_fittings_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, output_names] = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
S = num(pi * 0.02^2 / 4);
% 항목: {라이브러리 경로, 매개변수, 절점, 보존 포트 핸들, 입력 핸들 (없으면 ''), 출력 번호, 출력 핸들, 출력 단위}
% Elbow는 A와 B가 모두 왼쪽 포트 (L1, L2)다.
switch name
    case 'G1'
        F = 'SimscapeFluids_lib/Gas/Pipes & Fittings/';
        E = 'fl_lib/Gas/Elements/';
        N = 'fl_lib/Gas/Sensors/';
        blocks = {
            {[E 'Reservoir (G)'], {'pressure_input', 'true', 'reservoir_temperature', num(320), 'reservoir_temperature_unit', 'K', ...
                'area_A', S, 'area_A_unit', 'm^2'}, {'n0'}, {'L1'}, 'R1', [], {}, {}}
            {[N 'Flow Rate Sensor (G)'], {}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[F 'Elbow (G)'], {'elbow_type', '1', 'diameter_elbow', num(0.02), 'angle_elbow', num(90)}, {'n1', 'n2'}, {'L1', 'L2'}, '', [], {}, {}}
            {[F 'Elbow (G)'], {'elbow_type', '2', 'diameter_elbow', num(0.02), 'angle_elbow', num(45)}, {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
            {[E 'Reservoir (G)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(1.2e5), ...
                'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(320), 'reservoir_temperature_unit', 'K', ...
                'area_A', S, 'area_A_unit', 'm^2'}, {'n3'}, {'L1'}, '', [], {}, {}}
            {[N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        output_names = {'mdot', 'Phi', 'p2', 'T2'};
    case 'M1'
        F = 'SimscapeFluids_lib/Moist Air/Pipes & Fittings/';
        E = 'fl_lib/Moist Air/Elements/';
        N = 'fl_lib/Moist Air/Sensors/';
        U = 'fl_lib/Moist Air/Utilities/';
        reference_model = moist_air_basic_models('P0');
        humidity = {'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'reservoir_x_w', num(0.01)};
        blocks = {
            {[U 'Moist Air Properties (MA)'], reference_model.blocks{1}.params, {'n0'}, {'R1'}, '', [], {}, {}}
            {[E 'Reservoir (MA)'], [{'pressure_input', 'true', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(320), 'reservoir_temperature_unit', 'K', 'area_A', S, 'area_A_unit', 'm^2'}, humidity], ...
                {'n0'}, {'L1'}, 'R1', [], {}, {}}
            {[N 'Flow Rate Sensor (MA)'], {'energy_flow_measure', 'true'}, {'n0', 'n1'}, {'L1', 'R1'}, '', [1 2], {'R2', 'R3'}, {'kg/s', 'W'}}
            {[F 'Local Resistance (MA)'], {'resistance_loss_spec', '1', 'loss_coeff_AB', num(2), 'loss_coeff_BA', num(1.2), ...
                'flow_area', S}, {'n1', 'n2'}, {'L1', 'R1'}, '', [], {}, {}}
            {[F 'Elbow (MA)'], {'elbow_type', '1', 'diameter_elbow', num(0.02), 'angle_elbow', num(60)}, {'n2', 'n3'}, {'L1', 'L2'}, '', [], {}, {}}
            {[F 'Local Resistance (MA)'], {'resistance_loss_spec', '2', 'flow_area', S, ...
                'Re_TLU', vec([-2e4 -5e3 -1e3 -100 100 1e3 5e3 2e4]), 'loss_coeff_TLU', vec([0.9 1.0 1.2 1.5 1.6 1.3 1.1 1.0])}, ...
                {'n3', 'n4'}, {'L1', 'R1'}, '', [], {}, {}}
            {[E 'Reservoir (MA)'], [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(1.2e5), ...
                'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(320), 'reservoir_temperature_unit', 'K', 'area_A', S, 'area_A_unit', 'm^2'}, humidity], ...
                {'n4'}, {'L1'}, '', [], {}, {}}
            {[N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n2'}, {'L1'}, '', [3 4], {'R1', 'R2'}, {'Pa', 'K'}}
            {[N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n3'}, {'L1'}, '', [5 6], {'R1', 'R2'}, {'Pa', 'K'}}
            };
        output_names = {'mdot', 'Phi', 'p2', 'T2', 'p3', 'T3'};
    otherwise
        error('unknown model %s', name);
end

model = ['lib_fluid_systems_gas_moist_air_fittings_' name];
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
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(4e3), 'bias', num(1.21e5), ...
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
