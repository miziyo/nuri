function result = simscape_lib_electrical_batteries(output_folder, selected, tolerance_factor)
% 작업 172 (정확도 감사 3차): 배터리·연료 전지·태양 전지·냉각판 시험 모델을 Simscape (ee_lib, batt_lib, R2026a)로 풀어 CSV로 쓴다.
%   battery_equivalent_circuit_E1~E3, battery_hil_H1~H3, table_battery_T1~T3, fuel_cell_F1~F3, battery_cyclers_K1~K5,
%   cooling_plates_Q1~Q3, energy_sources_S1·S2·B1·B2
% 사례 이름은 '묶음_fixture 이름'이고 파일은 simscape_lib_electrical_<사례 이름>.csv다.
% 사용: simscape_lib_electrical_batteries()                   -> 모든 사례를 benchmarks/data/에 쓴다
%       simscape_lib_electrical_batteries(folder, names)      -> 고른 사례만 그 폴더에 쓴다 (예: {'table_battery_T1'})
%       simscape_lib_electrical_batteries(folder, names, 0.1) -> 허용 오차를 10배 줄여 쓴다 (기록 자체의 오차 확인용)
%       model = simscape_lib_electrical_batteries([], name)   -> 출력 인수가 있으면 모델만 만들고 이름을 돌려준다
% 회로, 매개변수, 처음 값, 출력 순서, 시각은 benchmarks/lib_electrical/*_fixtures.jl과 같다. 열은 [t, 출력...]이다.
% fixture의 표가 블록 기본 표에서 온 것이면 값을 적지 않고 블록에서 읽어 계산한다 (default_value).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, 가변 걸음. Simscape 지역 풀이기는 쓰지 않는다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   Battery Equivalent Circuit: L = [+], R = [−] (덩어리 열 모델이면 R = [−, H]).
%   Battery, Battery (Table-Based): L = [+, (q 또는 SOC)], R = [−].
%   Fuel Cell: L = [(양극 수분, 음극 수분), +], R = [(온도), −]. 출력 포트가 없어서 내부 변수는 Probe 블록으로 읽는다.
%   Charger, Discharger: L = [t], R = [+, −]. Cycler: L = [i, v, c] (Galvanostat은 [i], Potentiostat은 [v]), R = [+, −].
%   Active Interface: L = [V_csc, I_csc, SOC, +, −, H], R = [V_bat, I_csc, IsCharging, SOC, T].
%   Passive Interface: L = [I_csc, +, −], R = [V_bat, I_csc].
%   Passive Balancing Interface: L = [+, −] (마디 배열), R = [I_bat 입력, V_bat 출력] (벡터).
%   냉각판: L = [fluid_in, Surf1], R = [fluid_out, Tp, dT, dP, (Surf2)]. Solar Cell: L = [Ir, +], R = [−].

names = {'battery_equivalent_circuit_E1', 'battery_equivalent_circuit_E2', 'battery_equivalent_circuit_E3', ...
    'battery_hil_H1', 'battery_hil_H2', 'battery_hil_H3', 'table_battery_T1', 'table_battery_T2', 'table_battery_T3', ...
    'fuel_cell_F1', 'fuel_cell_F2', 'fuel_cell_F3', ...
    'battery_cyclers_K1', 'battery_cyclers_K2', 'battery_cyclers_K3', 'battery_cyclers_K4', 'battery_cyclers_K5', ...
    'cooling_plates_Q1', 'cooling_plates_Q2', 'cooling_plates_Q3', ...
    'energy_sources_S1', 'energy_sources_S2', 'energy_sources_B1', 'energy_sources_B2'};
if nargin >= 2 && ~isempty(selected)
    names = cellstr(selected);
end
if nargin < 3
    tolerance_factor = 1;
end
if nargout > 0
    result = build_case(names{1}, tolerance_factor);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
time_limit_s = 120;
for k = 1:numel(names)
    model = build_case(names{k}, tolerance_factor);
    cleanup = onCleanup(@() close_system(model, 0));
    timer = tic;
    out = sim(model, 'TimeOut', time_limit_s);
    if numel(out.tout) ~= output_count(model)
        error('%s: 제한 시간 %d s 안에 끝나지 않았다 (%d점).', names{k}, time_limit_s, numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_lib_electrical_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    fprintf('%s: %d점, %.1f s. t = 0 행:%s\n', names{k}, size(data, 1), toc(timer), sprintf(' %.6g', data(1, 2:end)));
    clear cleanup
end
end

function count = output_count(model)
count = numel(eval(get_param(model, 'OutputTimes')));
end

function model = build_case(key, tolerance_factor)
separator = find(key == '_', 1, 'last');
group = key(1:separator - 1);
name = key(separator + 1:end);
model = ['nuri_' key];
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system('fl_lib');
load_system('ee_lib');
load_system('batt_lib');
load_system('nesl_utility');
new_system(model);
switch group
    case 'battery_equivalent_circuit'
        blocks = equivalent_circuit_blocks(name);
        times = struct('E1', [3600, 1000], 'E2', [2400, 1000], 'E3', [1800, 1000]).(name);
    case 'battery_hil'
        blocks = hil_blocks(name);
        times = struct('H1', [250, 1000], 'H2', [200, 800], 'H3', [100, 400]).(name);
    case 'table_battery'
        blocks = table_battery_blocks(name);
        times = struct('T1', [3600, 1000], 'T2', [1200, 1000], 'T3', [1800, 1000]).(name);
    case 'fuel_cell'
        blocks = fuel_cell_blocks(name);
        times = [300, 600];
    case 'battery_cyclers'
        blocks = cycler_blocks(name);
        times = struct('K1', [400, 800], 'K2', [300, 600], 'K3', [400, 800], 'K4', [200, 400], 'K5', [200, 400]).(name);
    case 'cooling_plates'
        blocks = cooling_plate_blocks(name);
        times = [200, 400];
    case 'energy_sources'
        blocks = energy_source_blocks(name);
        times = struct('S1', [2, 400], 'S2', [2, 400], 'B1', [200, 400], 'B2', [3600, 400]).(name);
end
connect_blocks(model, blocks);
if strcmp(group, 'fuel_cell')
    add_fuel_cell_probe(model);
end
set_param(model, 'StopTime', num2str(times(1), 17), 'Solver', 'ode15s', ...
    'RelTol', num2str(1e-10 * tolerance_factor, 17), 'AbsTol', num2str(1e-12 * tolerance_factor, 17), ...
    'MaxStep', num2str(times(1) / 4000, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, %d)', times(1), times(2) + 1), 'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

% ---------------------------------------------------------------------------------------------------------------
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 절점 'y2'는 출력 2번, 'y2@C'는 단위를 지정한 출력, 'ground'는 전기 접지, 'tground'는 열 기준점이다.

function blocks = equivalent_circuit_blocks(name)
library = ['batt_lib/Cells/Battery Equivalent' newline 'Circuit'];
cells = 'simscape.battery.enum.cells.';
value = @(parameter) default_value(library, parameter);
ports = {'L1', 'p', 'R1', 'ground'};
extra = {};
switch name
    case 'E1'
        soc = '0.9';
        source = sine_parameters('-15', '-20', '1/600', '0');
        parameters = {'ThermalModel', [cells 'BatteryThermalModel.ConstantTemperature'], 'SimulationTemperature', '298.15', ...
            'RCPairs', [cells 'RCPairs.rc2'], 'SelfDischargeResistor', [cells 'BatteryEnable.Enabled']};
    case 'E2'
        soc = '0.95';
        source = sine_parameters('25', '0', '1/800', '0');
        parameters = {'ThermalModel', [cells 'BatteryThermalModel.TemperatureIndependent'], 'RCPairs', [cells 'RCPairs.rc1'], ...
            'CurrentDependence', [cells 'CurrentDependence.CurrentDirectionalityDependent'], ...
            'ChargeR0', ['1.3*' value('ChargeR0')], 'HysteresisModel', [cells 'HysteresisModel.oneStateModel'], ...
            'MaximumHysteresisVoltage', '0.03*ones(1, 7)', 'InstantaneousHysteresisVoltage', '0.004*ones(1, 7)', ...
            'HysteresisRate', '0.1', 'ExtrapolationMethod', 'simscape.enum.extrapolation.linear'};
    case 'E3'
        soc = '0.8';
        source = sine_parameters('20', '-30', '1/300', '0');
        cube = @(table) sprintf('cat(3, 1.2*%s, %s, 1.1*%s)', table, table, table);
        parameters = {'ThermalModel', [cells 'BatteryThermalModel.LumpedThermalMass'], 'BatteryThermalMass', '100', ...
            'RCPairs', [cells 'RCPairs.rc1'], 'CurrentDependence', [cells 'CurrentDependence.CurrentDependent'], ...
            'ResistanceCurrentBreakpoints', '[-50, 0, 50]', 'R0ThermalI', cube(value('R0Thermal')), ...
            'R1ThermalI', cube(value('R1Thermal')), 'Tau1ThermalI', cube(value('Tau1Thermal')), ...
            'ReversibleHeatModel', [cells 'ReversibleHeatModel.EntropicCoefficient'], ...
            'EntropicCoefficient', '-0.2*ones(1, 7)'};
        parameters = [parameters, high_target('batteryTemperature', '290')];
        ports = [ports, {'R2', 'h'}];
        H = 'fl_lib/Thermal/';
        extra = {
            {'Convection', [H 'Thermal Elements/Convective Heat Transfer'], {'area_unit', 'm^2', 'area', '1', ...
                'heat_tr_coeff_unit', 'W/(m^2*K)', 'heat_tr_coeff', '0.5'}, {'L1', 'h', 'R1', 'ambient'}}
            {'Ambient', [H 'Thermal Sources/Temperature Source'], {'temperature_unit', 'K', 'temperature', '298.15'}, ...
                {'L1', 'ambient'}}
            {'ThermalReference', [H 'Thermal Elements/Thermal Reference'], {}, {'L1', 'tground'}}
            temperature_sensor('Temperature', 'h', 'y2')
            };
end
parameters = [parameters, high_target('stateOfCharge', soc)];
blocks = [current_drive_blocks(source); {{'Battery', library, parameters, ports}
    voltage_sensor('Voltage', 'p', 'y1')}; extra];
end

function blocks = hil_blocks(name)
P = 'fl_lib/Physical Signals/';
yes = 'simscape.enum.tablebattery.enable.yes';
no = 'simscape.enum.tablebattery.enable.no';
switch name
    case 'H1'
        blocks = {capacitor('Battery', 'p', 'ground', '1000', '11')
            step_block('ChargeVoltage1', '50.05', '10', '11.5', 'v1'); step_block('ChargeVoltage2', '150.05', '0', '-1.5', 'v2')
            {'ChargeVoltage', [P 'Functions/PS Add'], {}, {'L1', 'v1', 'L2', 'v2', 'R1', 'v'}}
            constant_block('DischargeCurrent', '4', 'i'); constant_block('Soc', '0.7', 'soc')
            {'Ambient', 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature_unit', 'K', 'temperature', '300'}, ...
                {'L1', 'h'}}
            {'Interface', 'batt_lib/HIL/Active Interface', {'Rcsc', '1e-6', 'SOC_in_port', yes, 'SOC_out_port', yes, ...
                'thermal_port', 'simscape.enum.thermaleffects.model', 'temperature_port', yes}, {'L1', 'v', 'L2', 'i', ...
                'L3', 'soc', 'L4', 'p', 'L5', 'ground', 'L6', 'h', 'R1', 'y1', 'R2', 'y2', 'R3', 'y3', 'R4', 'y4', 'R5', 'y5'}}};
    case 'H2'
        blocks = {capacitor('Battery', 'p', 'ground', '1000', '11')
            {'DischargeCurrent', [P 'Sources/PS Sine Wave'], sine_parameters('3', '0', '0.01', '0'), {'R1', 'i'}}
            {'Interface', 'batt_lib/HIL/Passive Interface', {'SOC_out_port', no, 'temperature_port', no}, {'L1', 'i', ...
                'L2', 'p', 'L3', 'ground', 'R1', 'y1', 'R2', 'y2'}}};
    case 'H3'
        array = ['batt_lib/Connectors/Array of Electrical' newline 'Nodes Connector'];
        two = {'numInputConnections', 'simscape.battery.enum.thermal.numArrayOfNodesConnections.two'};
        blocks = {capacitor('Cell1', 'c1', 'ground', '100', '4.0'); capacitor('Cell2', 'c2', 'c1', '100', '4.1')
            constant_block('BleedCurrent', '[1, 0.5]', 'i')
            {'Positive', array, two, {'L1', 'c1', 'L2', 'c2', 'R1', 'plus'}}
            {'Negative', array, two, {'L1', 'ground', 'L2', 'c1', 'R1', 'minus'}}
            {'Interface', ['batt_lib/HIL/Passive Balancing' newline 'Interface'], {'balancingCircuitCount', '2'}, ...
                {'L1', 'plus', 'L2', 'minus', 'R1', 'i', 'R2', 'y1'}}};
end
end

function blocks = table_battery_blocks(name)
library = ['ee_lib/Sources/Battery' newline '(Table-Based)'];
enum = 'simscape.enum.tablebattery.';
column = @(parameter) ['reshape(' default_value(library, parameter) ', [], 1)'];
ports = {'L1', 'p', 'R1', 'ground'};
voltage = 'y1';
switch name
    case 'T1'
        soc = '0.95';
        drive = current_drive_blocks(sine_parameters('-15', '-20', '1/600', '0'));
        parameters = {'T_dependence', [enum 'temperature_dependence.no'], 'prm_dyn', [enum 'prm_dyn.rc2'], ...
            'R2_vec', ['1.5*' default_value(library, 'R1_vec')], 'tau2_vec', ['10*' default_value(library, 'tau1_vec')]};
    case 'T2'
        soc = '0.99';
        voltage = 'y2';
        ports = {'L1', 'p', 'L2', 'y1', 'R1', 'ground'};
        drive = current_drive_blocks(sine_parameters('30', '0', '1/400', '0'));
        resistance = [column('R0_vec') '*[2, 1, 0.7]'];
        parameters = {'T_dependence', [enum 'temperature_dependence.yes'], 'temperature', '300', ...
            'prm_dir', [enum 'prm_dir.currentDirectionality'], 'prm_dyn', [enum 'prm_dyn.rc1'], ...
            'prm_leak', [enum 'prm_leak.enabled'], 'SOC_port', [enum 'enable.yes'], ...
            'extrapolation_option', 'simscape.enum.extrapolation.linear', ...
            'V0_mat', [column('V0_vec') ' + [-0.02, 0, 0.01]'], 'R0_dis_mat', resistance, 'R0_ch_mat', ['1.2*' resistance], ...
            'R1_mat', [column('R1_vec') '*[1.5, 1, 0.8]'], 'tau1_mat', [column('tau1_vec') '*[1, 1, 1]'], ...
            'Rleak_vec', '[0.5, 0.5, 0.5]'};
    case 'T3'
        soc = '0.6';
        drive = {resistor('Load', 'p', 'ground', '0.05')};
        parameters = {'T_dependence', [enum 'temperature_dependence.no'], 'prm_dyn', [enum 'prm_dyn.rc1']};
end
blocks = [drive; {{'Battery', library, [parameters, high_target('stateOfCharge', soc)], ports}
    voltage_sensor('Voltage', 'p', voltage)}];
end

% 출력 [I, R_mem, λ_1 ... λ_N, V]는 add_fuel_cell_probe가 만든다.
function blocks = fuel_cell_blocks(name)
library = ['batt_lib/Cells/Fuel Cell Equivalent' newline 'Circuit'];
cells = 'simscape.battery.enum.cells.';
extra = {};
switch name
    case 'F1'
        source = sine_parameters('0', '-10', '1', '0');
        parameters = {};
        ports = {'L1', 'p', 'R1', 'ground'};
    case 'F2'
        source = sine_parameters('-4', '-6', '0.01', '0');
        extra = {{'Temperature', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant_unit', 'K', 'constant', '333.15'}, ...
            {'R1', 'temperature'}}};
        parameters = {'MoistureSpec', [cells 'MoistureSpec.lambda'], 'LambdaAnodeParameter', '10', ...
            'LambdaCathodeParameter', '14', 'InitialLambda', '12', 'NumSlices', '4', ...
            'DiffusionInterface', [cells 'BlockCoefficientInterface.heuristic'], ...
            'DragInterface', [cells 'BlockCoefficientInterface.heuristic'], 'DragScaleFactor', '0.8', ...
            'TemperatureInterface', [cells 'BlockInterface.inputs']};
        ports = {'L1', 'p', 'R1', 'temperature', 'R2', 'ground'};
    case 'F3'
        source = sine_parameters('0', '-8', '1', '0');
        extra = {step_block('Anode', '100', '0.6', '1.1', 'anode'); constant_block('Cathode', '0.9', 'cathode')};
        parameters = {'LambdaInterface', [cells 'BlockInterface.inputs'], 'InitialRH', '0.8', ...
            'DiffusionInterface', [cells 'BlockCoefficientInterface.lookup'], ...
            'DragInterface', [cells 'BlockCoefficientInterface.lookup'], 'CellTemperatureParameter', '320'};
        ports = {'L1', 'anode', 'L2', 'cathode', 'L3', 'p', 'R1', 'ground'};
end
blocks = [current_drive_blocks(source); extra; {{'Cell', library, parameters, ports}}];
end

% Probe 블록으로 셀 전류, 막 저항, 조각 수분, 단자 전압을 읽어 출력 1~4로 보낸다.
function add_fuel_cell_probe(model)
probe = [model '/Probe'];
add_block('nesl_utility/Probe', probe);
simscape.probe.setBoundBlock(probe, [model '/Cell']);
% setVariables는 사전순 이름만 받는다. outputs는 각 변수의 출력 번호다.
variables = ["fuelCellCurrent", "fuelCellMembrane.lambda", "fuelCellMembrane.resistanceMembrane", "fuelCellVoltage"];
outputs = [1, 3, 2, 4];
simscape.probe.setVariables(probe, variables);
probe_ports = get_param(probe, 'PortHandles');
for k = 1:numel(variables)
    add_vector_output(model, probe_ports.Outport(k), sprintf('y%d', outputs(k)));
end
for k = 1:numel(variables)
    set_param(sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
end

function blocks = cycler_blocks(name)
add = 'fl_lib/Physical Signals/Functions/PS Add';
devices = 'simscape.battery.enum.cyclers.device_configuration.';
switch name
    case 'K1'
        cycler = {step_block('Step1', '10.05', '0', '1', 's1'); step_block('Step2', '50.05', '0', '-1', 's2')
            step_block('Step3', '60.05', '0', '1', 's3'); step_block('Step4', '80.05', '0', '-1', 's4')
            {'Add1', add, {}, {'L1', 's1', 'L2', 's2', 'R1', 'a1'}}; {'Add2', add, {}, {'L1', 's3', 'L2', 's4', 'R1', 'a2'}}
            {'Add3', add, {}, {'L1', 'a1', 'L2', 'a2', 'R1', 'trigger'}}
            {'Cycler', 'batt_lib/Cyclers/Charger', {}, {'L1', 'trigger', 'R1', 'p', 'R2', 'ground'}}};
    case 'K2'
        cycler = {step_block('Step', '20.05', '0', '1', 'trigger')
            {'Cycler', 'batt_lib/Cyclers/Discharger', {}, {'L1', 'trigger', 'R1', 'p', 'R2', 'ground'}}};
    case 'K3'
        cycler = {constant_block('CurrentTarget', '3', 'i'); constant_block('VoltageTarget', '10.8', 'v')
            step_block('Step1', '20.05', '0', '1.5', 's1'); step_block('Step2', '120.05', '0', '1', 's2')
            {'Selector', add, {}, {'L1', 's1', 'L2', 's2', 'R1', 'c'}}
            {'Cycler', 'batt_lib/Cyclers/Cycler', {}, {'L1', 'i', 'L2', 'v', 'L3', 'c', 'R1', 'p', 'R2', 'ground'}}};
    case 'K4'
        cycler = {constant_block('CurrentTarget', '2', 'i')
            {'Cycler', 'batt_lib/Cyclers/Cycler', {'current_option', 'simscape.battery.enum.cyclers.positive_current.Charge', ...
                'configuration_option', [devices 'Galvanostat']}, {'L1', 'i', 'R1', 'p', 'R2', 'ground'}}};
    case 'K5'
        cycler = {constant_block('VoltageTarget', '11.5', 'v')
            {'Cycler', 'batt_lib/Cyclers/Cycler', {'configuration_option', [devices 'Potentiostat']}, ...
                {'L1', 'v', 'R1', 'p', 'R2', 'ground'}}};
end
blocks = [{capacitor('Battery', 'b', 'ground', '1000', '11'); current_sensor('Current', 'b', 'p', 'y1')
    voltage_sensor('Voltage', 'p', 'y2')}; cycler];
end

% 셀 하나가 0.1 × 0.1 m 판 전체를 덮는다. 판 격자는 2 × 5다. 물 물성은 Nuri와 같은 표를 쓴다 (thermal_liquid_pipe_models).
% 출력 [판 요소 온도, dT, dP, 셀 온도...].
function blocks = cooling_plate_blocks(name)
T = 'fl_lib/Thermal Liquid/';
water = thermal_liquid_pipe_models('P1');
reservoir = {'reservoir_temperature_unit', 'K', 'reservoir_temperature', '300', 'area_unit', 'm^2', 'area', '2e-5'};
geometry = {'plateDimX', '2', 'plateDimY', '5', 'numBattThermalNodes1', '1', 'dimensionThermalNodes1', '[0.1, 0.1]', ...
    'locationThermalNodes1', '[0.05, 0.05]'};
directions = 'simscape.battery.enum.thermal.coolingChannelsDirection.';
ports = {'L1', 'in', 'L2', 'cell1', 'R1', 'out', 'R2', 'y1', 'R3', 'y2', 'R4', 'y3@Pa'};
switch name
    case 'Q1'
        library = 'Edge Cooling';
        special = {'selectEdgeOrientation', 'simscape.battery.enum.thermal.coolingEdgeDirection.alongX0'};
    case 'Q2'
        library = 'Parallel Channels';
        special = {'plateConnectivity', 'simscape.battery.enum.thermal.coolingPlateConnectivity.doubleSided', ...
            'numBattThermalNodes2', '1', 'dimensionThermalNodes2', '[0.1, 0.1]', 'locationThermalNodes2', '[0.05, 0.05]', ...
            'nChannels', '4', 'selectChannelOrientation', [directions 'alongX']};
        ports = [ports, {'R5', 'cell2'}];
    case 'Q3'
        library = 'U-shaped Channels';
        special = {'nPartitions', '1', 'selectChannelOrientation', [directions 'alongX']};
end
blocks = [{
    {'Water', [T 'Utilities/Thermal Liquid' newline 'Settings (TL)'], water.blocks{1}.params, {'R1', 'in'}}
    {'Inlet', [T 'Elements/Reservoir (TL)'], reservoir, {'L1', 'r'}}
    {'Pump', [T 'Sources/Flow Rate Source' newline '(TL)'], {'source_type', 'foundation.enum.constant_controlled.constant', ...
        'mass_flow_unit', 'kg/s', 'mass_flow', '2e-3', 'area_unit', 'm^2', 'area', '2e-5'}, {'L1', 'r', 'R1', 'in'}}
    {'Outlet', [T 'Elements/Reservoir (TL)'], reservoir, {'L1', 'out'}}
    {'ThermalReference', 'fl_lib/Thermal/Thermal Elements/Thermal Reference', {}, {'L1', 'tground'}}
    {'Plate', ['batt_lib/Thermal/' library], [special, geometry], ports}
    }; cell_blocks('1', '0.5', '20', 'y4')];
if strcmp(name, 'Q2')
    blocks = [blocks; cell_blocks('2', '0.3', '10', 'y5')];
end
end

function blocks = cell_blocks(index, mass_kg, heat_W, output)
H = 'fl_lib/Thermal/';
node = ['cell' index];
blocks = {
    {['CellMass' index], [H 'Thermal Elements/Thermal Mass'], [{'mass', mass_kg, 'sp_heat', '900'}, high_target('T', '300')], ...
        {'L1', node}}
    {['Heat' index], [H 'Thermal Sources/Heat Flow Rate Source'], {'heat_flow', heat_W}, {'L1', node, 'R1', 'tground'}}
    temperature_sensor(['Temperature' index], node, output)
    };
end

function blocks = energy_source_blocks(name)
switch name
    case 'S1'
        blocks = solar_blocks({}, sine_parameters('500', '500', '1', '0'), '0.05');
        return
    case 'S2'
        % 블록은 음수 TRP1을 받지 않는다. TRP1 = -0.5의 온도 환산을 Rp에 미리 곱하고 TRP1 = 0으로 둔다.
        parameters = {'prm', 'ee.enum.sources.solar_cell_prm.eightParameter', 'Is', '1e-8', 'Is2', '1e-6', 'ec', '1.3', ...
            'N2', '2', 'Rs', '0.01', 'Rp', '50*(320/298.15)^(-0.5)', 'Iph', '6', 'N_series', '36', 'N_parallel', '2', 'TIPH1', '1e-3', ...
            'TRS1', '0.5', 'TRP1', '0', 'TFIXED_unit', 'K', 'TFIXED', '320'};
        blocks = solar_blocks(parameters, sine_parameters('200', '800', '1', '0'), '3');
        return
end
enum = 'simscape.enum.battery.';
if strcmp(name, 'B1')
    source = sine_parameters('0.5', '0', '1/20', '0');
    parameters = {'R1', '0.1', 'prm_R2', [enum 'prm_R2.enabled'], 'R2', '2000', 'prm_dyn', [enum 'prm_dyn.rc2'], ...
        'Rp1', '0.05', 'tau1', '10', 'Rp2', '0.02', 'tau2', '100'};
    ports = {'L1', 'p', 'R1', 'ground'};
    extra = {resistor('Load', 'p', 'ground', '10'); voltage_sensor('Voltage', 'p', 'y1')};
else
    source = sine_parameters('20', '0', '1/1800', '0');
    parameters = [{'prm_AH', [enum 'prm_AH.finite'], 'prm_dir', [enum 'prm_dir.enabled'], 'R1_ch', '0.05', 'R1_dis', '0.08', ...
        'prm_dyn', [enum 'prm_dyn.rc1'], 'Rp1', '0.01', 'tau1', '60', 'charge_measurement_port', [enum 'enable.yes']}, ...
        high_target('charge', '30')];
    ports = {'L1', 'p', 'L2', 'y1@C', 'R1', 'ground'};
    extra = {voltage_sensor('Voltage', 'p', 'y2')};
end
blocks = [current_drive_blocks(source); {{'Battery', 'ee_lib/Sources/Battery', parameters, ports}}; extra];
end

function blocks = solar_blocks(parameters, irradiance, load_Ohm)
blocks = {{'Irradiance', 'fl_lib/Physical Signals/Sources/PS Sine Wave', irradiance, {'R1', 'irradiance'}}
    {'Cell', 'ee_lib/Sources/Solar Cell', parameters, {'L1', 'irradiance', 'L2', 'p', 'R1', 'ground'}}
    resistor('Load', 'p', 'ground', load_Ohm); voltage_sensor('Voltage', 'p', 'y1')};
end

% ---------------------------------------------------------------------------------------------------------------
% 공통 부품.

% 블록 기본 표를 그대로 읽어 식에 쓴다 (값을 스크립트에 옮겨 적지 않는다).
function value = default_value(library, parameter)
load_system(strtok(library, '/'));
value = ['(' get_param(library, parameter) ')'];
end

% 신호 u [A]를 마디 p로 보내는 전류 원천.
function blocks = current_drive_blocks(parameters)
blocks = {{'CurrentSignal', 'fl_lib/Physical Signals/Sources/PS Sine Wave', parameters, {'R1', 'u'}}
    {'CurrentSource', 'fl_lib/Electrical/Electrical Sources/Controlled Current Source', {}, ...
        {'L1', 'p', 'R1', 'u', 'R2', 'ground'}}};
end

% 직렬 저항 0.1 Ω인 커패시터 (전지 대신 쓴다).
function block = capacitor(name, positive, negative, capacitance_F, initial_V)
block = {name, 'fl_lib/Electrical/Electrical Elements/Capacitor', ...
    [{'c', capacitance_F, 'r', '0.1', 'g', '0'}, high_target('vc', initial_V)], {'L1', positive, 'R1', negative}};
end

function block = step_block(name, time_s, before, after, node)
block = {name, 'fl_lib/Physical Signals/Sources/PS Step', {'step_time', time_s, 'initial_value', before, ...
    'final_value', after}, {'R1', node}};
end

function block = constant_block(name, value, node)
block = {name, 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', value}, {'R1', node}};
end

function block = resistor(name, from, to, resistance_Ohm)
block = {name, 'fl_lib/Electrical/Electrical Elements/Resistor', {'R', resistance_Ohm}, {'L1', from, 'R1', to}};
end

function block = current_sensor(name, from, to, output)
block = {name, 'fl_lib/Electrical/Electrical Sensors/Current Sensor', {}, {'L1', from, 'R2', to, 'R1', output}};
end

function block = voltage_sensor(name, node, output)
block = {name, 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor', {}, {'L1', node, 'R2', 'ground', 'R1', output}};
end

function block = temperature_sensor(name, node, output)
block = {name, 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor', {}, {'L1', node, 'R1', 'tground', 'R2', output}};
end

% 변수의 처음 목표값을 우선순위 High로 둔다 (단위는 블록 기본 단위).
function parameters = high_target(variable, value)
parameters = {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, value};
end

function parameters = sine_parameters(amplitude, bias, frequency_Hz, phase_rad)
parameters = {'amplitude', amplitude, 'bias', bias, 'frequency_SI', frequency_Hz, 'frequency_SI_unit', 'Hz', ...
    'phase', phase_rad, 'phase_unit', 'rad'};
end

function connect_blocks(model, blocks)
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'off');
nodes = containers.Map();
output_count = 0;
for b = 1:numel(blocks)
    spec = blocks{b};
    path = [model '/' spec{1}];
    add_block(spec{2}, path, 'Position', [100 + 160 * b, 100, 180 + 160 * b, 260]);
    for p = 1:2:numel(spec{3})
        set_param(path, spec{3}{p}, spec{3}{p + 1});
    end
    handles = get_param(path, 'PortHandles');
    ports = spec{4};
    for p = 1:2:numel(ports)
        index = str2double(ports{p}(2:end));
        if ports{p}(1) == 'L'
            handle = handles.LConn(index);
        else
            handle = handles.RConn(index);
        end
        node = ports{p + 1};
        if ~isempty(regexp(node, '^y\d+(@.*)?$', 'once'))
            add_output(model, handle, node);
            output_count = output_count + 1;
        elseif isKey(nodes, node)
            add_line(model, nodes(node), handle, 'autorouting', 'on');
        else
            nodes(node) = handle;
        end
    end
end
% 출력 번호는 모든 출력을 만든 뒤에 정한다.
for k = 1:output_count
    set_param(sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
reference = 'tground';
if isKey(nodes, 'ground')
    reference = 'ground';
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
    ground = get_param([model '/Ground'], 'PortHandles');
    add_line(model, ground.LConn(1), nodes('ground'), 'autorouting', 'on');
end
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes(reference), 'autorouting', 'on');
end

% 물리 신호 출력 하나. node는 'y3' 또는 'y3@단위'다.
function add_output(model, handle, node)
parts = strsplit(node, '@');
converter = [model '/' parts{1} '_ps'];
add_block('nesl_utility/PS-Simulink Converter', converter);
if numel(parts) > 1
    set_param(converter, 'Unit', parts{2});
end
converter_ports = get_param(converter, 'PortHandles');
add_line(model, handle, converter_ports.LConn(1), 'autorouting', 'on');
add_vector_output(model, converter_ports.Outport(1), parts{1});
end

% Simulink 신호를 1차원 벡터로 펴서 Outport에 보낸다 (벡터나 행렬 신호도 받는다).
function add_vector_output(model, signal, name)
vector = [model '/' name '_vector'];
outport = [model '/' name];
add_block('simulink/Math Operations/Reshape', vector);
add_block('simulink/Sinks/Out1', outport);
vector_ports = get_param(vector, 'PortHandles');
outport_ports = get_param(outport, 'PortHandles');
add_line(model, signal, vector_ports.Inport(1), 'autorouting', 'on');
add_line(model, vector_ports.Outport(1), outport_ports.Inport(1), 'autorouting', 'on');
end
