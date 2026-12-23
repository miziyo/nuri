function result = simscape_lib_fluid_valves(output_folder, selected, tolerance_factor)
% 작업 175 (정확도 감사 6차 ①): benchmarks/lib_fluid_valves의 시험 모델 10개 (작업 400, 402, 404, 405, 406)를
% Simscape Fluids (등온 액체)와 Fluids (Hydraulics)로 푼다. 사용법은 simscape_lib_driveline_vehicles.m과 같다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   IL 압력·유량 원천: L = [A, 신호], R = [B]. IL 유량 센서: L = [A], R = [B, M]. IL 압력 센서 (절대): L = [A], R = [P].
%   IL Orifice, Overlapping, Gate, Needle, Poppet: L = [A, S], R = [B]. IL Spool Orifice: L = [S, A], R = [B]. IL Ball: L = [A, S], R = [B].
%   IL 4방향 3위치: L = [S, A, B], R = [P, T]. IL 3방향 감압: L = [P, T], R = [A].
%   H 밸브와 가변 오리피스: L = [S, A], R = [B]. H 4방향: L = [A, B], R = [S, P, T]. H 압력 원천: L = [P], R = [S, T].
%   H Shuttle: L = [B], R = [A1, A]. H Counterbalance: L = [B, P], R = [L]. H Reducing, Relief: L = [A], R = [B].
%
% 유체는 우리 기본 유체의 값을 그대로 준다. 압력 신호는 Pa, 위치 신호는 m, 각 신호는 rad 단위를 붙인다.

T = simscape_record_tools();
prefix = 'simscape_lib_fluid_valves_';
names = {'orifices_400_V1', 'orifices_400_V2', 'directional_valves_402_D1', 'directional_valves_402_D2', ...
    'flow_control_valves_404_F1', 'flow_control_valves_404_F2', 'pressure_control_valves_405_P1', ...
    'pressure_control_valves_405_P2', 'pressure_path_valves_406_C1', 'pressure_path_valves_406_C2'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(key) build_case(T, key);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, key)
libraries = {'SimscapeFluids_lib', 'sh_lib'};
for k = 1:numel(libraries)
    load_system(libraries{k});
end
name = key(end - 1:end);
stops = struct('V1', 1, 'V2', 0.2, 'D1', 1, 'D2', 0.5, 'F1', 1, 'F2', 0.2, 'P1', 1, 'P2', 0.4, 'C1', 1, 'C2', 0.5);
O = 'SimscapeFluids_lib/Isothermal Liquid/Valves & Orifices/';
H = 'sh_lib/';
hydraulic = any(strcmp(name, {'V2', 'D2', 'F2', 'P2', 'C2'}));
reynolds = {'lam_spec', '2', 'Re_cr', '12'};
switch name
    case 'V1'
        blocks = {sine('Supply', 'u', 'Pa', 1e6, 2e6, 1, 0); pressure_source('tank', 'n1', 'u'); flow_sensor('n1', 'n3', 'y1@kg/s'); pressure_sensor('n2', 'y2@Pa')
            {'Orifice', [O 'Orifices/Orifice (IL)'], {'del_S', '4e-3', 'area_max', '1e-5', 'area_leak', '1e-10'}, {'L1', 'n3', 'L2', 's1', 'R1', 'n2'}}
            sine('Position1', 's1', 'm', 2e-3, 2e-3, 1.5, 0); chamber('n2', 1e-3)
            {'Spool', [O 'Orifices/Spool Orifice (IL)'], {'diameter_hole', '3e-3', 'num_hole', '2', 'area_leak', '1e-10'}, {'L1', 's2', 'L2', 'n2', 'R1', 'tank'}}
            sine('Position2', 's2', 'm', 1.5e-3, 1.5e-3, 2, 0.5)
            {'Overlap', [O 'Orifices/Variable Overlapping~Orifice (IL)'], {'diameter_sleeve', '4e-3', 'diameter_case', '3e-3', 'S0', '3.5e-3', 'area_leak', '1e-10'}, ...
                {'L1', 'n2', 'L2', 's3', 'R1', 'tank'}}; sine('Position3', 's3', 'm', 1e-3, 1.5e-3, 0.7, 0)
            {'Annular', [O 'Orifices/Annular Leakage (IL)'], {'length', '1e-2', 'eccentricity', '0.3 * 2e-5', 'radius_in', '4.98e-3', 'radius_out', '5e-3'}, ...
                {'L1', 'n2', 'R1', 'tank'}}};
    case 'V2'
        blocks = {sine('Supply', 'u', 'Pa', 2e6, 5e6, 5, 0); h_pressure_source('n1', 'u'); h_pressure_sensor('n2', 'y1@Pa'); h_chamber('n2', 2e-4)
            {'Inertia', [H 'Orifices/Fixed Orifice with~Fluid Inertia'], [{'area', '2e-5', 'length', '0.02', 'C_d', '0.7'}, reynolds], {'L1', 'n1', 'R1', 'n2'}}
            {'Variable', [H 'Orifices/Variable Orifice'], [{'area_max', '3e-5', 'opening_max', '4e-4'}, reynolds], {'L1', 's1', 'L2', 'n2', 'R1', 'tank'}}
            sine('Position1', 's1', 'm', 2e-4, 2e-4, 7, 0)
            {'Slot', [H 'Orifices/Orifice with~Variable Area Slot'], [{'w', '5e-3'}, reynolds], {'L1', 's2', 'L2', 'n2', 'R1', 'tank'}}
            sine('Position2', 's2', 'm', 1e-4, 5e-5, 3, 0.3); with_unit(T.constant_signal('Overlap', 's3', 0), 'm')
            {'Annular', [H 'Orifices/Annular Orifice'], {'orifice_r', '1e-2', 'insert_r', '1e-2 - 2e-5', 'ecc', '1e-5', 'length', '1e-2'}, {'L1', 's3', 'L2', 'n2', 'R1', 'tank'}}};
    case 'D1'
        % 경로의 열림은 한쪽 끝 위치 S_max로 준다: PA, BT는 S_max = 4e-3 − 오프셋, PB, AT는 부호가 반대다.
        spec = 'fluids.isothermal_liquid.valves_orifices.directional_control_valves.enum.directional_valve_area_spec.identical';
        valve = {'area_spec', spec, 'del_S_max', '4e-3', 'area_max', '1e-5', 'area_leak', '1e-10', ...
            'S_max_PA', '4.2e-3', 'S_max_PB', '-4.2e-3', 'S_max_AT', '-3.9e-3', 'S_max_BT', '3.9e-3'};
        blocks = {pressure_sensor('a', 'y1@Pa'); pressure_sensor('b', 'y2@Pa'); sine('Position', 's', 'm', 3e-3, 0.5e-3, 1, 0)
            with_unit(T.constant_signal('Supply', 'u', 4e6), 'Pa'); pressure_source('tank', 'p', 'u')
            {'Valve', [O 'Directional Control~Valves/4-Way 3-Position~Directional Valve~(IL)'], valve, {'L1', 's', 'L2', 'a', 'L3', 'b', 'R1', 'p', 'R2', 'tank'}}
            chamber('a', 5e-5); chamber('b', 5e-5)
            {'Leak', 'fl_lib/Isothermal Liquid/Elements/Laminar Leakage (IL)', {'diameter', '1e-3', 'length', '0.5'}, {'L1', 'a', 'R1', 'b'}}};
    case 'D2'
        % 처음 열림은 블록 기본값의 비율 (최대 열림의 반)을 지킨다.
        half = {'x_0_P_A1', '-2.5e-4', 'x_0_P_A2', '-2.5e-4', 'x_0_P_T1', '2.5e-4', 'x_0_T1_T', '2.5e-4', 'x_0_P_B', '-2.5e-4', 'x_0_B_T', '-2.5e-4'};
        blocks = {h_pressure_sensor('a', 'y1@Pa'); h_pressure_sensor('b', 'y2@Pa'); sine('Position', 's', 'm', 4e-4, 0, 2, 0)
            with_unit(T.constant_signal('Supply', 'u', 1e7), 'Pa'); h_pressure_source('p', 'u')
            {'Valve', [H 'Valves/Directional Valves/4-Way Directional~Valve K'], [{'area_max', '5e-5', 'opening_max', '5e-4'}, half, reynolds], ...
                {'L1', 'a', 'L2', 'b', 'R1', 's', 'R2', 'p', 'R3', 'tank'}}
            h_chamber('a', 1e-4); h_chamber('b', 1e-4)
            {'Leak', 'fl_lib/Hydraulic/Hydraulic Elements/Linear Hydraulic~Resistance', {'resistance', '5e11'}, {'L1', 'a', 'R1', 'b'}}};
    case 'F1'
        F = [O 'Flow Control Valves/'];
        P = 'fluids.isothermal_liquid.valves_orifices.flow_control_valves.enum.';
        blocks = {sine('Supply', 'u', 'Pa', 1e6, 2e6, 1, 0); pressure_source('tank', 'n1', 'u'); flow_sensor('n1', 'n3', 'y1@kg/s'); pressure_sensor('n2', 'y2@Pa'); chamber('n2', 1e-3)
            {'Ball', [F 'Ball Valve (IL)'], {'area_port', 'pi * 10^2 / 4', 'area_ball', 'pi * 8^2 / 4', 'area_leak', '1e-10'}, {'L1', 'n3', 'L2', 's1', 'R1', 'n2'}}
            sine('Position1', 's1', 'rad', 0.6, 0.8, 1.5, 0)
            {'Gate', [F 'Gate Valve (IL)'], {'diam_orifice', '4e-3'}, {'L1', 'n2', 'L2', 's2', 'R1', 'tank'}}; sine('Position2', 's2', 'm', 2e-3, 2e-3, 2, 0.5)
            {'Needle', [F 'Needle Valve (IL)'], {'diam_orifice', '3e-3', 'cone_angle', '60'}, {'L1', 'n2', 'L2', 's3', 'R1', 'tank'}}; sine('Position3', 's3', 'm', 1e-3, 1e-3, 0.7, 0)
            {'Poppet', [F 'Poppet Valve (IL)'], {'poppet_geometry', [P 'poppet_geometry.round_ball'], 'valve_seat_spec', [P 'poppet_valve_seat_spec.sharp'], ...
                'diam_ball', '6e-3', 'diam_orifice', '4e-3'}, {'L1', 'n2', 'L2', 's4', 'R1', 'tank'}}; sine('Position4', 's4', 'm', 1e-3, 1e-3, 1.2, 1)};
    case 'F2'
        F = [H 'Valves/Flow Control Valves/'];
        flow = [{'C_d', '0.7'}, reynolds];
        blocks = {sine('Supply', 'u', 'Pa', 2e6, 5e6, 5, 0); h_pressure_source('n1', 'u'); h_pressure_sensor('n2', 'y1@Pa'); h_chamber('n2', 2e-4)
            {'Poppet', [F 'Poppet Valve'], [{'d_stem', '6e-3', 'cone_angle', '90'}, flow], {'L1', 's1', 'L2', 'n1', 'R1', 'n2'}}; sine('Position1', 's1', 'm', 5e-4, 5e-4, 7, 0)
            {'Gate', [F 'Gate Valve'], [{'d_gate', '2e-3'}, flow], {'L1', 's2', 'L2', 'n2', 'R1', 'tank'}}; sine('Position2', 's2', 'm', 1e-3, 1e-3, 3, 0.3)
            {'Needle', [F 'Needle Valve'], [{'d_orif', '2e-3', 'cone_angle', '90'}, flow], {'L1', 's3', 'L2', 'n2', 'R1', 'tank'}}; sine('Position3', 's3', 'm', 5e-4, 5e-4, 4, 0)
            {'Ball', [F 'Ball Valve'], [{'valve_seat_spec', '2', 'cone_ang', '90', 'd_ball', '4e-3', 'd_orif', '2.5e-3'}, flow], {'L1', 's4', 'L2', 'n2', 'R1', 'tank'}}
            sine('Position4', 's4', 'm', 5e-4, 5e-4, 6, 1)};
    case 'P1'
        blocks = {pressure_sensor('a', 'y1@Pa'); pressure_sensor('b', 'y2@Pa'); sine('Pump', 'q', 'kg/s', 0.1, 0.2, 2, 0)
            {'PumpSource', 'fl_lib/Isothermal Liquid/Sources/Flow Rate Source~(IL)', {}, {'L1', 'tank', 'L2', 'q', 'R1', 'a'}}; chamber('a', 1e-3); chamber('b', 5e-4)
            {'Relief', [O 'Pressure Control~Valves/Pressure Relief~Valve (IL)'], {'p_set_differential', '3', 'p_range', '0.5', 'area_max', '1e-5'}, {'L1', 'a', 'R1', 'tank'}}
            {'Reducing', [O 'Pressure Control~Valves/Pressure-Reducing~Valve (IL)'], {'p_set_gauge', '1', 'p_range', '1', 'area_max', '1e-5'}, {'L1', 'a', 'R1', 'b'}}
            fixed_orifice('b', 3e-6)};
    case 'P2'
        blocks = {sine('Supply', 'u', 'Pa', 2e6, 4e6, 5, 0); h_pressure_source('n1', 'u'); h_pressure_sensor('n2', 'y1@Pa'); h_chamber('n2', 2e-4)
            {'Check', [H 'Valves/Directional Valves/Check Valve'], [{'area_max', '1e-5'}, reynolds], {'L1', 'n1', 'R1', 'n2'}}
            {'Relief', [H 'Valves/Pressure Control~Valves/Pressure Relief~Valve'], [{'area_max', '2e-5', 'pres_set', '4.5e6', 'reg_range', '5e5'}, reynolds], {'L1', 'n2', 'R1', 'tank'}}
            {'Orifice', [H 'Orifices/Fixed Orifice'], [{'area', '1e-6'}, reynolds], {'L1', 'n2', 'R1', 'tank'}}};
    case 'C1'
        blocks = {pressure_sensor('a', 'y1@Pa'); sine('Supply', 'u', 'Pa', 5e5, 2e6, 1, 0); pressure_source('tank', 'p', 'u'); sine('Pump', 'q', 'kg/s', 0.05, 0.05, 1.3, 0)
            {'PumpSource', 'fl_lib/Isothermal Liquid/Sources/Flow Rate Source~(IL)', {}, {'L1', 'tank', 'L2', 'q', 'R1', 'a'}}; chamber('a', 5e-4)
            {'Valve', [O 'Pressure Control~Valves/Pressure-Reducing~3-Way Valve (IL)'], {'p_set_differential', '1', 'p_range', '0.2', 'p_tran', '0.1', 'area_max', '1e-5'}, ...
                {'L1', 'p', 'L2', 'tank', 'R1', 'a'}}; fixed_orifice('a', 1e-6)};
    case 'C2'
        % 카운터밸런스는 스프링 강성과 시정수가 있다. 열림 범위 1e6 Pa에 맞춘 강성과 아주 작은 시정수를 준다.
        valve = {'pres_set', '1.2e7', 'spring_cp', '2e8', 'or_opening_max', '5e-3', 'or_area_max', '1e-5', 'A_leak', '1e-12', 'time_const', '1e-7', ...
            'or_lam_spec', '2', 'or_Re_cr', '12', 'check_area_max', '1e-5', 'check_pres_crack', '1e4', 'check_pres_max', '1e5', 'check_lam_spec', '2', 'check_Re_cr', '12'};
        blocks = {h_pressure_sensor('l', 'y1@Pa'); h_pressure_sensor('b', 'y2@Pa'); sine('SupplyA', 'ua', 'Pa', 2e6, 3e6, 3, 0); h_pressure_source('a', 'ua')
            with_unit(T.constant_signal('SupplyA1', 'ua1', 3e6), 'Pa'); renamed(h_pressure_source('a1', 'ua1'), 'SourceA1')
            {'Shuttle', [H 'Valves/Directional Valves/Shuttle Valve'], [{'area_max', '2e-5'}, reynolds], {'L1', 'l', 'R1', 'a1', 'R2', 'a'}}
            h_chamber('l', 2e-4); h_chamber('b', 2e-4)
            {'Counterbalance', [H 'Valves/Flow Control Valves/Counterbalance Valve'], valve, {'L1', 'b', 'L2', 'a1', 'R1', 'l'}}
            {'Orifice', [H 'Orifices/Fixed Orifice'], [{'area', '2e-6'}, reynolds], {'L1', 'b', 'R1', 'tank'}}};
end
if hydraulic
    fluid = {'density', '961.8732', 'viscosity_kin', '7.128305e-6'};
    if strcmp(name, 'C2')
        fluid = {'density', '850', 'viscosity_kin', '18e-6'};
    end
    blocks = [blocks; {{'Tank', 'fl_lib/Hydraulic/Hydraulic Elements/Hydraulic Reference', {}, {'L1', 'tank'}}
        {'Fluid', 'fl_lib/Hydraulic/Hydraulic Utilities/Custom Hydraulic~Fluid', fluid, {'R1', 'tank'}}}];
else
    blocks = [blocks; {{'Tank', 'fl_lib/Isothermal Liquid/Elements/Reservoir (IL)', {}, {'L1', 'tank'}}
        {'Fluid', 'fl_lib/Isothermal Liquid/Utilities/Isothermal Liquid~Properties (IL)', {}, {'R1', 'tank'}}}];
end
case_data = struct('blocks', {blocks}, 'stop_s', stops.(name), 'steps', 200);
end

function block = sine(name, node, unit, amplitude, bias, frequency_Hz, phase_rad)
number = @(value) num2str(value, 17);
block = {name, 'fl_lib/Physical Signals/Sources/PS Sine Wave', {'amplitude_unit', unit, 'amplitude', number(amplitude), 'bias_unit', unit, ...
    'bias', number(bias), 'frequency_SI', number(frequency_Hz), 'frequency_SI_unit', 'Hz', 'phase', number(phase_rad), 'phase_unit', 'rad'}, {'R1', node}};
end

function block = with_unit(block, unit)
block{3} = [{'constant_unit', unit}, block{3}];
end

function block = renamed(block, name)
block{1} = name;
end

function block = pressure_source(from, to, signal)
block = {'Source', 'fl_lib/Isothermal Liquid/Sources/Pressure Source (IL)', {}, {'L1', from, 'L2', signal, 'R1', to}};
end

function block = flow_sensor(from, to, output)
block = {'FlowSensor', 'fl_lib/Isothermal Liquid/Sensors/Flow Rate Sensor~(IL)', {}, {'L1', from, 'R1', to, 'R2', output}};
end

function block = pressure_sensor(node, output)
block = {['Sensor' node], 'fl_lib/Isothermal Liquid/Sensors/Pressure Sensor (IL)', {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, ...
    {'L1', node, 'R1', output}};
end

function block = chamber(node, volume)
block = {['Chamber' node], 'fl_lib/Isothermal Liquid/Elements/Constant Volume~Chamber (IL)', {'volume', num2str(volume, 17), 'p_I_specify', 'on', ...
    'p_I_priority', 'High', 'p_I', '0.101325'}, {'L1', node}};
end

function block = fixed_orifice(node, area)
block = {'Orifice', 'SimscapeFluids_lib/Isothermal Liquid/Valves & Orifices/Orifices/Orifice (IL)', {'orifice_type', ...
    'foundation.enum.constant_variable.constant', 'orifice_area_constant', num2str(area, 17)}, {'L1', node, 'R1', 'tank'}};
end

function block = h_pressure_source(node, signal)
block = {'Source', 'fl_lib/Hydraulic/Hydraulic Sources/Hydraulic Pressure~Source', {}, {'L1', node, 'R1', signal, 'R2', 'tank'}};
end

function block = h_pressure_sensor(node, output)
block = {['Sensor' node], 'fl_lib/Hydraulic/Hydraulic Sensors/Hydraulic Pressure~Sensor', {}, {'L1', node, 'R1', 'tank', 'R2', output}};
end

function block = h_chamber(node, volume)
block = {['Chamber' node], 'fl_lib/Hydraulic/Hydraulic Elements/Constant Volume~Hydraulic Chamber', {'ch_volume', num2str(volume, 17), ...
    'pressure_specify', 'on', 'pressure_priority', 'High', 'pressure', '0'}, {'L1', node}};
end
