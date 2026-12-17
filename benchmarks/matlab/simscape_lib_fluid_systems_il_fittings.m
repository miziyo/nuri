function model = simscape_lib_fluid_systems_il_fittings(output_folder, name)
% 작업 500 (lib_fluid_systems): 등온 액체 이음 시험 모델 F1, F2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_il_fittings()          -> benchmarks/data/simscape_lib_fluid_systems_il_fittings_F1.csv, F2.csv
%       model = simscape_lib_fluid_systems_il_fittings([], name) -> 모델만 만든다.
% 모델은 benchmarks/lib_fluid_systems/il_fittings_fixtures.jl의 F1, F2와 같다.
% 선택 매개변수 (열거형)는 숫자로 준다: Local Resistance (IL) 손실 1 일정, 2 표; Elbow (IL) 1 부드럽게 굽음, 2 꺾임;
%   Area Change (IL) 1 급격, 2 점진, 3 표. 숫자가 거부되면 실패 파일에 남으므로 열거형 이름으로 고친다.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 출력 시각은 linspace(0, 1, 101).

names = {'F1', 'F2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_il_fittings_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, output_names] = build_model(name)
num = @(value) num2str(value, 17);
vec = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
F = 'SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/';
IL = 'fl_lib/Isothermal Liquid/';
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(2e7), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
reservoir_in = {'pressure_input', 'true'};
reservoir_out = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(2e5), 'reservoir_pressure_unit', 'Pa'};
absolute = {'pressure_measure', 'foundation.enum.pressure_measure.absolute'};
switch name
    case 'F1'
        amplitude = 2.5e5;
        bias = 3e5;
        blocks = {
            {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, 0, []}
            {[IL 'Elements/Reservoir (IL)'], reservoir_in, {'n0'}, 1, []}
            {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'n1'}, 0, 1}
            {[F 'Local Resistance (IL)'], {'resistance_loss_spec', '1', 'loss_coeff_AB', num(2.5), 'loss_coeff_BA', num(1.2), ...
                'flow_area', num(2e-4), 'Re_c', num(150)}, {'n1', 'n2'}, 0, []}
            {[F 'Elbow (IL)'], {'elbow_type', '1', 'diameter_elbow', num(0.016), 'angle_elbow', num(60), 'Re_c', num(150)}, {'n2', 'n3'}, 0, []}
            % Simscape는 S_A > S_B만 받는다. 확대 (n3 2e-4 -> n4 5e-4)는 A를 n4에 잇는다.
            {[F 'Area Change (IL)'], {'loss_coeff_spec', '1', 'area_A', num(5e-4), 'area_B', num(2e-4), 'Re_c', num(150)}, {'n4', 'n3'}, 0, []}
            {[F 'Pipe Bend (IL)'], {'diameter_bend', num(0.025), 'bend_radius', num(0.05), 'angle_bend', num(135), ...
                'elevation_gain', num(0.4), 'g', num(9.81), 'roughness', num(2e-5), 'dynamic_compressibility', 'false'}, {'n4', 'n5'}, 0, []}
            {[F 'Area Change (IL)'], {'loss_coeff_spec', '2', 'area_A', num(5e-4), 'area_B', num(1.5e-4), 'cone_angle', num(30), ...
                'k_expansion', num(1.1), 'k_contraction', num(0.9), 'Re_c', num(150)}, {'n5', 'n6'}, 0, []}
            {[F 'Elbow (IL)'], {'elbow_type', '2', 'diameter_elbow', num(0.014), 'angle_elbow', num(40), 'Re_c', num(150)}, {'n6', 'n7'}, 0, []}
            {[F 'Local Resistance (IL)'], {'resistance_loss_spec', '2', 'flow_area', num(1.5e-4), 'Re_c', num(150)}, {'n7', 'n8'}, 0, []}
            {[IL 'Elements/Reservoir (IL)'], reservoir_out, {'n8'}, 0, []}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n2'}, 0, 2}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n3'}, 0, 3}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n4'}, 0, 4}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n5'}, 0, 5}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n6'}, 0, 6}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n7'}, 0, 7}
            };
        output_names = {'mdot', 'p2', 'p3', 'p4', 'p5', 'p6', 'p7'};
    case 'F2'
        amplitude = 2e5;
        bias = 2.5e5;
        blocks = {
            {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, 0, []}
            {[IL 'Elements/Reservoir (IL)'], reservoir_in, {'n0'}, 1, []}
            {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0', 'n1'}, 0, 1}
            {[F 'Area Change (IL)'], {'loss_coeff_spec', '3', 'area_A', num(1.5e-4), 'area_B', num(1e-4), 'Re_c', num(150), ...
                'Re_TLU', vec([10 20 30 40 50 100 200 500 1000 2000]), ...
                'loss_contraction_TLU', vec([1.5 1.3 1.2 1.1 1.0 0.9 0.8 0.7 0.6 0.5]), ...
                'loss_expansion_TLU', vec([2.0 1.9 1.8 1.7 1.6 1.4 1.2 1.0 0.95 0.9])}, {'n1', 'n2'}, 0, []}
            {[IL 'Elements/Constant Volume Chamber (IL)'], {'volume', num(5e-3), 'p_I_specify', 'on', 'p_I_priority', 'High', ...
                'p_I', num(2e5), 'p_I_unit', 'Pa'}, {'n2'}, 0, []}
            {[F 'Pipe Bend (IL)'], {'diameter_bend', num(0.006), 'bend_radius', num(0.5), 'angle_bend', num(180), ...
                'elevation_gain', num(-0.5), 'g', num(9.81), 'roughness', num(15e-6), 'dynamic_compressibility', 'true', ...
                'p0', num(2e5), 'p0_unit', 'Pa'}, {'n2', 'n3'}, 0, []}
            {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n3', 'n4'}, 0, 2}
            {[F 'Elbow (IL)'], {'elbow_type', '1', 'diameter_elbow', num(0.008), 'angle_elbow', num(90), 'Re_c', num(150)}, {'n4', 'n5'}, 0, []}
            {[IL 'Elements/Reservoir (IL)'], reservoir_out, {'n5'}, 0, []}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n2'}, 0, 3}
            {[IL 'Sensors/Pressure Sensor (IL)'], absolute, {'n3'}, 0, 4}
            };
        output_names = {'mdot_in', 'mdot_out', 'p2', 'p3'};
    otherwise
        error('unknown model %s', name);
end

model = ['lib_fluid_systems_il_fittings_' name];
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
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/u1'], 'amplitude', num(amplitude), 'bias', num(bias), ...
    'frequency_SI', '1', 'frequency_SI_unit', 'Hz', 'phase', '0');
for k = 1:numel(blocks)
    item = blocks{k};
    block = sprintf('%s/b%d', model, k);
    add_block(item{1}, block, item{2}{:});
    ports = get_param(block, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    if numel(item{3}) == 2
        if isempty(ports.RConn)
            % Elbow (IL), Pipe Bend (IL)는 A와 B가 모두 왼쪽이다.
            conserving = ports.LConn(1:2);
        else
            conserving = [ports.LConn(1) ports.RConn(1)];
        end
    else
        conserving = handles(1);
    end
    signals = setdiff(handles, conserving, 'stable');
    for j = 1:numel(item{3})
        nodes = connect_node(model, nodes, item{3}{j}, conserving(j));
    end
    if item{4} > 0
        source = get_param([model '/u1'], 'PortHandles');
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
