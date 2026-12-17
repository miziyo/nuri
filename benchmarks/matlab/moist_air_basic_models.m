function model = moist_air_basic_models(name)
% 작업 059e1: 습공기 기본 망 시험 모델의 매개변수와 Simscape 블록 목록.
% 블록 항목의 꼴은 gas_basic_models.m과 같다 (lib, params, ports, handles, input, outputs).
% 출력 번호는 Nuri 망의 출력 순서 (부품을 더한 순서)와 같다. 체적실 F는 9열로 펼친다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 모든 모델에 Moist Air Properties (MA) 블록을 둔다. 표 원자료는 benchmarks/data/moist_air_tables.csv
% (Nuri가 공개 물성식으로 만든 표)다. 체적실과 열 질량의 시작값은 High 목표로 둔다. 모든 매개변수를 SI 단위로 적는다.
% 습공기 블록 포트: 체적실 L1 A, L2 B, L3 C, R1 W, R2 F, R3 H. 저장조 입력 R1 T, R2 P, R3 습도.
% 국부 조임 L1 A, R1 B, L2 AR. 유량 센서 L1 A, R1 B, 출력 L2, R2, R3, R4. 압력·온도 센서 L1 A (차이: R1 B).

E = 'Moist Air/Elements/';
N = 'Moist Air/Sensors/';
U = 'Moist Air/Utilities/';
H = 'Thermal/Thermal Elements/';
TS = 'Thermal/Thermal Sources/';
high = @(variable, value, unit) {[variable '_priority'], 'foundation.enum.Priority.High', variable, num2str(value, 17), [variable '_unit'], unit};
high_thermal = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
area = @(name, value) {name, num(value), [name '_unit'], 'm^2'};
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-13';
model.output_widths = struct('F', 9);
switch name
    case 'P0'
        % 물성 파생 확인: 저장조 (101325 Pa, x_w 0.001 지정, 온도 입력 −50~340 °C) 절점의 열역학·수송 물성.
        model.t_end = 2;
        model.n_out = 401;
        model.inputs = [195 418.15 0.25 -pi/2];
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (MA)'], [{'temperature_input', 'true', 'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', '101325', 'reservoir_pressure_unit', 'Pa', 'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'reservoir_x_w', '0.001'}, area('area_A', 1e-3)], {'n0'}, {'L1'}), 1, {'R1'})
            with_outputs(item([N 'Thermodynamic Properties Sensor (MA)'], {'enthalpy', 'true', 'density', 'true', 'specific_heat', 'true'}, {'n0'}, {'L1'}), [1 2 3], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Transport Properties Sensor (MA)'], {'dynamic_viscosity_measure', 'true', 'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'}, {'n0'}, {'L1'}), [4 5 6], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n0'}, {'L1'}), [7 8], {'R1', 'R2'})
            };
        model.output_names = {'h', 'rho', 'cp', 'mu', 'k', 'Pr', 'p', 'T'};
        model.output_units = {'J/kg', 'kg/m^3', 'J/(kg*K)', 'Pa*s', 'W/(m*K)', '1', 'Pa', 'K'};
    case 'MA1'
        % 흐름 뒤집힘, 포화 없음. 기본 습공기 물성 (Moist Air Properties 블록, 기본 스칼라).
        % 입력 저장조 n0 (압력 u1, 온도 u2, 상대 습도 u3) → 유량 센서 (ṁ, V̇ 실제, Φ, ṁ_w) → n1
        % → 가변 국부 조임 (면적 u4) → 3포트 체적실 (A n2, B n3, C n6, 열 h) → 유동 저항 (K₂) → n4 → 저장조 (대기, x_w 지정).
        % C → 유동 저항 (K₁, ρ_nom > 0) → n7 → 저장조 (지정 압력과 온도, HR 지정). n6에 막음, n7–n0에 무한 저항.
        % h → 열 저항 → 열 질량 hm. 센서: n2 절대 압력·온도, n2–n1 압력·온도 차, n3 게이지 압력. 체적실 W와 F (9개).
        model.t_end = 4;
        % 압력 입력의 위상 0.2 rad: 조임 흐름이 뒤집히는 시각 (약 1.08, 1.79, 3.08, 3.79 s)이 출력 시각에서 떨어진다.
        % 출력 시각의 |ṁ|는 1.4e-4 kg/s 이상이다 (포트 대류의 전환 폭 2 G_th ≈ 1.4e-6 kg/s의 100배).
        model.inputs = [0.4e5 1.2e5 0.5 0.2; 10 320 0.25 0; 0.05 0.15 0.5 1; 0.5e-5 1e-5 1 0];
        p = struct('area_port', 1e-3, 'S_max', 2e-5, 'V', 2e-3, 'pc0', 1e5, 'Tc0', 315, 'RHc0', 0.2, ...
            'dp_B', 2e4, 'mdot_B', 0.01, 'dp_C', 3e4, 'mdot_C', 0.005, 'rho_C', 1.2, ...
            'x_w_out', 0.005, 'p_C', 1.1e5, 'T_C', 310, 'HR_C', 0.004, 'R_th', 0.5, 'm_th', 0.5, 'c_th', 500, 'Tm0', 315);
        model.p = p;
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (MA)'], [{'pressure_input', 'true', 'temperature_input', 'true', 'humidity_input', 'true'}, area('area_A', p.area_port)], {'n0'}, {'L1'}), [1 2 3], {'R2', 'R1', 'R3'})
            with_outputs(item([N 'Flow Rate Sensor (MA)'], {'volumetric_flow_measure', 'true', 'energy_flow_measure', 'true', 'vapor_flow_measure', 'true'}, {'n0', 'n1'}, {'L1', 'R1'}), [1 2 3 4], {'R2', 'R3', 'R4', 'L2'})
            with_input(item([E 'Local Restriction (MA)'], [area('max_area', p.S_max), area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'}), 4, {'L2'})
            with_outputs(item([E 'Constant Volume Chamber (MA)'], [{'num_ports', 'foundation.enum.num_ports.three', 'volume', num(p.V), 'volume_unit', 'm^3'}, area('area_A', p.area_port), area('area_B', p.area_port), area('area_C', p.area_port), high('p_init', p.pc0, 'Pa'), high('T_init', p.Tc0, 'K'), high('RH_init', p.RHc0, '1')], {'n2', 'n3', 'n6', 'h'}, {'L1', 'L2', 'L3', 'R3'}), [5 6], {'R1', 'R2'})
            item([E 'Flow Resistance (MA)'], [{'delta_p_nominal', num(p.dp_B), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_B), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'})
            item([E 'Reservoir (MA)'], [{'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', 'reservoir_x_w', num(p.x_w_out)}, area('area_A', p.area_port)], {'n4'}, {'L1'})
            item([E 'Flow Resistance (MA)'], [{'delta_p_nominal', num(p.dp_C), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_C), 'mdot_nominal_unit', 'kg/s', 'rho_nominal', num(p.rho_C), 'rho_nominal_unit', 'kg/m^3'}, area('area', p.area_port)], {'n6', 'n7'}, {'L1', 'R1'})
            item([E 'Reservoir (MA)'], [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_C), 'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', 'reservoir_temperature', num(p.T_C), 'reservoir_temperature_unit', 'K', 'humidity_spec', 'foundation.enum.HumiditySpec.HumidityRatio', 'reservoir_HR', num(p.HR_C)}, area('area_A', p.area_port)], {'n7'}, {'L1'})
            item([E 'Cap (MA)'], {}, {'n6'}, {'L1'})
            item([E 'Infinite Flow Resistance (MA)'], {}, {'n7', 'n0'}, {'L1', 'R1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high_thermal('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [7 8], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'reference', 'foundation.enum.MeasurementReference.difference', 'temperature', 'true'}, {'n2', 'n1'}, {'L1', 'R1'}), [9 10], {'R2', 'R3'})
            with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'pressure_spec', 'foundation.enum.PressureMeasementSpec.Gauge'}, {'n3'}, {'L1'}), 11, {'R1'})
            };
        model.output_names = {'mdot', 'qdot', 'phi', 'mdot_w', 'W', 'F', 'p2', 'T2', 'dp21', 'dT21', 'p3g'};
        model.output_units = {'kg/s', 'm^3/s', 'W', 'kg/s', 'kg/s', '1', 'Pa', 'K', 'Pa', 'K', 'Pa'};
    case 'MA2'
        % 응결. Moist Air Properties 블록 (p_atm 0.95e5 Pa, D_w 30 mm²/s).
        % 저장조 n0 (지정 1.3e5 Pa, 300 K, 습구 온도 297 K) → 고정 국부 조임 (2e-5 m²) → n1 → 2포트 체적실 (A n1, B n2, 열 h)
        % → 유량 센서 (ṁ, V̇ 표준, ṁ_w) → n3 → 유동 저항 → n4 → 저장조 (대기, 295 K, 몰분율 0.015).
        % h → 열 저항 → 온도 원천 s (입력 u1: 기준 대비 온도) → 기준 0 K. 냉각 뒤 가열로 응결이 시작하고 멈춘다.
        model.t_end = 4;
        model.inputs = [20 295 0.25 pi];
        p = struct('area_port', 1e-3, 'p0', 1.3e5, 'T0', 300, 'Tw0', 297, 'S_R', 2e-5, 'V', 1e-3, 'pc0', 1.1e5, ...
            'Tc0', 298, 'RHc0', 0.8, 'tau_cond', 0.05, 'dp', 2e4, 'mdot', 0.01, 'T_out', 295, 'y_out', 0.015, 'R_th', 0.2);
        model.p = p;
        TR = 'Thermal/Thermal Elements/Thermal Reference';
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct('p_atm', 0.95e5, 'D_w', 30e-6)), {'n0'}, {'R1'})
            item([E 'Reservoir (MA)'], [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p0), 'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', 'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K', 'humidity_spec', 'foundation.enum.HumiditySpec.WetBulbTemperature', 'reservoir_Tw', num(p.Tw0), 'reservoir_Tw_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            item([E 'Local Restriction (MA)'], [{'restriction_type', 'foundation.enum.restriction_type.fixed'}, area('restriction_area', p.S_R), area('area', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'})
            with_outputs(item([E 'Constant Volume Chamber (MA)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'volume_unit', 'm^3', 'time_constant_cond', num(p.tau_cond), 'time_constant_cond_unit', 's'}, area('area_A', p.area_port), area('area_B', p.area_port), high('p_init', p.pc0, 'Pa'), high('T_init', p.Tc0, 'K'), high('RH_init', p.RHc0, '1')], {'n1', 'n2', 'h'}, {'L1', 'L2', 'R3'}), [1 2], {'R1', 'R2'})
            with_outputs(item([N 'Flow Rate Sensor (MA)'], {'volumetric_flow_measure', 'true', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.standard', 'vapor_flow_measure', 'true'}, {'n2', 'n3'}, {'L1', 'R1'}), [3 4 5], {'R2', 'R3', 'L2'})
            item([E 'Flow Resistance (MA)'], [{'delta_p_nominal', num(p.dp), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'})
            item([E 'Reservoir (MA)'], [{'temperature_spec', 'foundation.enum.temperature_spec.specified', 'reservoir_temperature', num(p.T_out), 'reservoir_temperature_unit', 'K', 'humidity_spec', 'foundation.enum.HumiditySpec.MoleFraction', 'reservoir_y_w', num(p.y_out)}, area('area_A', p.area_port)], {'n4'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 's'}, {'L1', 'R1'})
            with_input(item([TS 'Controlled Temperature Source'], {}, {'s', 'g'}, {'L1', 'R2'}), 1, {'R1'})
            item(TR, {}, {'g'}, {'L1'})
            };
        model.output_names = {'W', 'F', 'mdot', 'qdot_std', 'mdot_w'};
        model.output_units = {'kg/s', '1', 'kg/s', 'm^3/s', 'kg/s'};
    case 'P1'
        % 습도 지정 확인: 유량이 0인 저장조 8개 (무한 저항으로 이어 물성 블록 하나를 같이 씀)의 비습도를
        % Moisture & Trace Gas Sensor로 잰다. 열: 압력 [Pa], 온도 [K], 지정 방식, 값, RH_ws.
        % Simscape는 포화를 넘는 지정 (RH > RH_ws 등)을 오류로 거부한다. 그래서 값은 모두 포화 안이다.
        model.t_end = 0.01;
        model.n_out = 2;
        model.inputs = zeros(0, 4);
        cases = {1.2e5, 305, 'RelativeHumidity', 0.6, 1
            1.2e5, 305, 'MoleFraction', 0.02, 1
            1.2e5, 305, 'HumidityRatio', 0.012, 1
            1.2e5, 305, 'WetBulbTemperature', 298, 1
            0.9e5, 280, 'RelativeHumidity', 0.75, 0.8
            0.9e5, 280, 'WetBulbTemperature', 279, 0.9
            1.2e5, 305, 'SpecificHumidity', 0.014, 0.95
            2e5, 260, 'RelativeHumidity', 0.7, 1};
        model.probe_cases = cases;
        value_name = struct('RelativeHumidity', 'reservoir_RH', 'MoleFraction', 'reservoir_y_w', ...
            'HumidityRatio', 'reservoir_HR', 'WetBulbTemperature', 'reservoir_Tw', 'SpecificHumidity', 'reservoir_x_w');
        blocks = {item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n1'}, {'R1'})};
        for k = 1:size(cases, 1)
            node = sprintf('n%d', k);
            spec_name = cases{k, 3};
            params = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(cases{k, 1}), ...
                'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(cases{k, 2}), 'reservoir_temperature_unit', 'K', ...
                'humidity_spec', ['foundation.enum.HumiditySpec.' spec_name], value_name.(spec_name), num(cases{k, 4}), ...
                'RH_ws', num(cases{k, 5})};
            if strcmp(spec_name, 'WetBulbTemperature')
                params = [params, {'reservoir_Tw_unit', 'K'}];
            end
            blocks{end + 1} = item([E 'Reservoir (MA)'], params, {node}, {'L1'}); %#ok<AGROW>
            blocks{end + 1} = with_outputs(item([N 'Moisture & Trace Gas Sensor (MA)'], ...
                {'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity'}, {node}, {'L1'}), k, {'R1'}); %#ok<AGROW>
            if k > 1
                blocks{end + 1} = item([E 'Infinite Flow Resistance (MA)'], {}, {sprintf('n%d', k - 1), node}, {'L1', 'R1'}); %#ok<AGROW>
            end
        end
        model.blocks = blocks';
        model.output_names = arrayfun(@(k) sprintf('x%d', k), 1:size(cases, 1), 'UniformOutput', false);
        model.output_units = repmat({'1'}, 1, size(cases, 1));
    case 'P2'
        % 작업 059e2 센서 확인: 유량 0인 저장조 5개 (무한 저항으로 이어 물성 블록 하나를 같이 씀).
        % 저장조마다 열역학 센서 4개 (h, ρ, c_p, s. 기준: 표·혼합, 기준 온도 증기·혼합, 기준 온도 액체·혼합, 표·건공기),
        % 수송 센서 1개 (μ, ν, k, Pr), 습도 센서 5개 (RH, x_w, y_w, HR, T_w). 저장조 하나에 출력 25개.
        model.t_end = 0.01;
        model.n_out = 2;
        model.inputs = zeros(0, 4);
        cases = {1.2e5, 305, 'RelativeHumidity', 0.6
            0.9e5, 263.15, 'RelativeHumidity', 0.8
            1e5, 300, 'SpecificHumidity', 0
            2e5, 400, 'RelativeHumidity', 0.3
            101325, 350, 'MoleFraction', 0.2};
        model.probe_cases = cases;
        value_name = struct('RelativeHumidity', 'reservoir_RH', 'MoleFraction', 'reservoir_y_w', ...
            'SpecificHumidity', 'reservoir_x_w');
        thermo = {'PropertyTables', 'mixture'; 'ReferenceTemperatureVapor', 'mixture'; ...
            'ReferenceTemperatureLiquid', 'mixture'; 'PropertyTables', 'dry_air_trace_gas'};
        humidity = {'RelativeHumidity', 'SpecificHumidity', 'MoleFraction', 'HumidityRatio', 'WetBulbTemperature'};
        humidity_units = {'1', '1', '1', '1', 'K'};
        blocks = {item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n1'}, {'R1'})};
        names = {};
        units = {};
        out = 0;
        for k = 1:size(cases, 1)
            node = sprintf('n%d', k);
            spec_name = cases{k, 3};
            params = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(cases{k, 1}), ...
                'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
                'reservoir_temperature', num(cases{k, 2}), 'reservoir_temperature_unit', 'K', ...
                'humidity_spec', ['foundation.enum.HumiditySpec.' spec_name], value_name.(spec_name), num(cases{k, 4})};
            blocks{end + 1} = item([E 'Reservoir (MA)'], params, {node}, {'L1'}); %#ok<AGROW>
            if k > 1
                blocks{end + 1} = item([E 'Infinite Flow Resistance (MA)'], {}, {sprintf('n%d', k - 1), node}, {'L1', 'R1'}); %#ok<AGROW>
            end
            for j = 1:size(thermo, 1)
                blocks{end + 1} = with_outputs(item([N 'Thermodynamic Properties Sensor (MA)'], ...
                    {'enthalpy', 'true', 'density', 'true', 'specific_heat', 'true', 'entropy', 'true', ...
                    'enthalpy_reference', ['foundation.enum.EnthalpyReference.' thermo{j, 1}], ...
                    'measurement_mass_spec', ['foundation.enum.measurement_mass_spec.' thermo{j, 2}]}, {node}, {'L1'}), ...
                    out + (1:4), {'R1', 'R2', 'R3', 'R4'}); %#ok<AGROW>
                names = [names, arrayfun(@(q) sprintf('c%d_th%d_%s', k, j, q{1}), {'h', 'rho', 'cp', 's'}, 'UniformOutput', false)]; %#ok<AGROW>
                units = [units, {'J/kg', 'kg/m^3', 'J/(kg*K)', 'J/(kg*K)'}]; %#ok<AGROW>
                out = out + 4;
            end
            blocks{end + 1} = with_outputs(item([N 'Transport Properties Sensor (MA)'], ...
                {'dynamic_viscosity_measure', 'true', 'kinematic_viscosity_measure', 'true', ...
                'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'}, {node}, {'L1'}), ...
                out + (1:4), {'R1', 'R2', 'R3', 'R4'}); %#ok<AGROW>
            names = [names, arrayfun(@(q) sprintf('c%d_%s', k, q{1}), {'mu', 'nu', 'k', 'Pr'}, 'UniformOutput', false)]; %#ok<AGROW>
            units = [units, {'Pa*s', 'm^2/s', 'W/(m*K)', '1'}]; %#ok<AGROW>
            out = out + 4;
            for j = 1:numel(humidity)
                blocks{end + 1} = with_outputs(item([N 'Moisture & Trace Gas Sensor (MA)'], ...
                    {'humidity_spec', ['foundation.enum.HumiditySpec.' humidity{j}]}, {node}, {'L1'}), out + 1, {'R1'}); %#ok<AGROW>
                names{end + 1} = sprintf('c%d_%s', k, humidity{j}); %#ok<AGROW>
                units{end + 1} = humidity_units{j}; %#ok<AGROW>
                out = out + 1;
            end
        end
        model.blocks = blocks';
        model.output_names = names;
        model.output_units = units;
    case 'MA3'
        % 작업 059e2: MA2 망에 센서와 Measurement Selector를 더한다. 출력 1~5는 MA2와 같다.
        % 체적실 출구 절점 n2: 습구 온도 (6), 상대 습도 (7), h·ρ·c_p·s (8~11, 기준 온도 액체, 혼합), μ·ν·k·Pr (12~15).
        % 체적실 F → 선택기 1 (상대 습도, 질량 분율: P, T, W, G, D = 16~20), 선택기 2 (습도비, 몰분율: 21~25).
        model = moist_air_basic_models('MA2');
        model.name = name;
        sensors = {
            with_outputs(item([N 'Moisture & Trace Gas Sensor (MA)'], {'humidity_spec', 'foundation.enum.HumiditySpec.WetBulbTemperature'}, {'n2'}, {'L1'}), 6, {'R1'})
            with_outputs(item([N 'Moisture & Trace Gas Sensor (MA)'], {}, {'n2'}, {'L1'}), 7, {'R1'})
            with_outputs(item([N 'Thermodynamic Properties Sensor (MA)'], {'enthalpy', 'true', 'density', 'true', 'specific_heat', 'true', 'entropy', 'true', 'enthalpy_reference', 'foundation.enum.EnthalpyReference.ReferenceTemperatureLiquid'}, {'n2'}, {'L1'}), 8:11, {'R1', 'R2', 'R3', 'R4'})
            with_outputs(item([N 'Transport Properties Sensor (MA)'], {'kinematic_viscosity_measure', 'true', 'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'}, {'n2'}, {'L1'}), 12:15, {'R1', 'R2', 'R3', 'R4'})
            with_outputs(item([N 'Measurement Selector (MA)'], {}, {'F_signal'}, {'L1'}), 16:20, {'R1', 'R2', 'R3', 'R4', 'R5'})
            with_outputs(item([N 'Measurement Selector (MA)'], {'moisture_spec', 'foundation.enum.moisture_spec.humidity_ratio', 'trace_gas_spec', 'foundation.enum.trace_gas_spec.mole_fraction'}, {'F_signal'}, {'L1'}), 21:25, {'R1', 'R2', 'R3', 'R4', 'R5'})
            };
        % 체적실 F 신호를 선택기와 잇는다 (F_signal 마디).
        model.blocks{4}.ports{end + 1} = 'F_signal';
        model.blocks{4}.handles{end + 1} = 'R2';
        model.blocks = [model.blocks; sensors];
        model.output_names = [model.output_names, {'Tw2', 'RH2', 'h2', 'rho2', 'cp2', 's2', 'mu2', 'nu2', 'k2', 'Pr2', ...
            'P_a', 'T_a', 'W_a', 'G_a', 'D_a', 'P_b', 'T_b', 'W_b', 'G_b', 'D_b'}];
        model.output_units = [model.output_units, {'K', '1', 'J/kg', 'kg/m^3', 'J/(kg*K)', 'J/(kg*K)', 'Pa*s', 'm^2/s', 'W/(m*K)', '1', ...
            'Pa', 'K', '1', '1', '1', 'Pa', 'K', '1', '1', '1'}];
    case 'P3'
        % 작업 059e3a 원천과 분리기 확인 (정적): 갈래 10개. 갈래 k: 저장조 a_k → 유량 센서 1 → 장치 → 유량 센서 2
        % → 유동 저항 (1e4 Pa, 0.05 kg/s) → 저장조 b_k. 장치 출구 절점 (센서 2 쪽)에 압력·온도 센서.
        % 갈래의 첫 절점을 무한 저항으로 이어 물성 블록 하나를 같이 쓴다. 출력: 센서 1 (ṁ, V̇ 실제, Φ, ṁ_w),
        % 분리기 (W, D), 센서 2 (ṁ, V̇, Φ, ṁ_w), 절점 (p, T). 장치 면적은 1e-3 m².
        % 갈래 7의 부피 유량은 0.005 m³/s다 (0.01이면 Simscape의 시작 풀이가 수렴하지 않는다).
        model.t_end = 0.01;
        model.n_out = 2;
        model.inputs = zeros(0, 4);
        ps = [E(1:end - 9) 'Sources/'];
        const = {'source_type', 'foundation.enum.constant_controlled.constant'};
        none = {'power_spec', 'foundation.enum.power_spec.none'};
        vol = {'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric'};
        actual = {'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.actual'};
        areas = [area('area_A', 1e-3), area('area_B', 1e-3)];
        dp = @(value) {'pressure_differential', num(value), 'pressure_differential_unit', 'Pa'};
        mf = @(value) {'mass_flow', num(value), 'mass_flow_unit', 'kg/s'};
        vf = @(value) {'volumetric_flow', num(value), 'volumetric_flow_unit', 'm^3/s'};
        sep = @(condensed, rho) [{'vapor_condensed', condensed, 'delta_p_nominal', '10000', 'delta_p_nominal_unit', 'Pa', ...
            'mdot_nominal', '0.05', 'mdot_nominal_unit', 'kg/s', 'rho_nominal', num(rho), 'rho_nominal_unit', 'kg/m^3'}, area('area', 1e-3)];
        % 열: 장치 라이브러리, 매개변수, 분리기 여부, [p_a T_a RH_a p_b T_b RH_b].
        forward = [1.2e5 300 0.5 1.0e5 320 0.3];
        devices = {
            [ps 'Pressure Source (MA)'], [const, dp(2e4), areas], false, forward
            [ps 'Pressure Source (MA)'], [const, dp(-3e4), areas], false, forward
            [ps 'Pressure Source (MA)'], [const, dp(1e4), none, areas], false, forward
            [ps 'Flow Rate Source (MA)'], [const, mf(0.02), areas], false, forward
            [ps 'Flow Rate Source (MA)'], [const, mf(-0.02), areas], false, forward
            [ps 'Flow Rate Source (MA)'], [const, vol, vf(0.01), none, areas], false, forward
            [ps 'Flow Rate Source (MA)'], [const, vol, actual, vf(0.005), none, areas], false, forward
            [ps 'Flow Rate Source (MA)'], [const, vol, actual, vf(-0.01), areas], false, forward
            [E 'Moisture Separator (MA)'], sep('false', 0), true, forward
            [E 'Moisture Separator (MA)'], sep('true', 1.2), true, [0.95e5 290 0.7 1.2e5 330 0.4]};
        model.probe_cases = devices;
        reservoir = @(c) {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(c(1)), ...
            'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', num(c(2)), 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num(c(3))};
        sensor = {'volumetric_flow_measure', 'true', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.actual', ...
            'energy_flow_measure', 'true', 'vapor_flow_measure', 'true'};
        blocks = {item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'a1'}, {'R1'})};
        names = {};
        units = {};
        flow_units = {'kg/s', 'm^3/s', 'W', 'kg/s'};
        out = 0;
        for k = 1:size(devices, 1)
            c = devices{k, 4};
            a = sprintf('a%d', k); n1 = sprintf('m%d', k); n2 = sprintf('o%d', k); n3 = sprintf('q%d', k); b = sprintf('b%d', k);
            blocks{end + 1} = item([E 'Reservoir (MA)'], reservoir(c(1:3)), {a}, {'L1'}); %#ok<AGROW>
            blocks{end + 1} = with_outputs(item([N 'Flow Rate Sensor (MA)'], sensor, {a, n1}, {'L1', 'R1'}), out + (1:4), {'R2', 'R3', 'R4', 'L2'}); %#ok<AGROW>
            names = [names, arrayfun(@(j) sprintf('k%d_in%d', k, j), 1:4, 'UniformOutput', false)]; %#ok<AGROW>
            units = [units, flow_units]; %#ok<AGROW>
            out = out + 4;
            device = item(devices{k, 1}, devices{k, 2}, {n1, n2}, {'L1', 'R1'});
            if devices{k, 3}
                device = with_outputs(device, out + (1:2), {'L2', 'L3'});
                names = [names, {sprintf('k%d_W', k), sprintf('k%d_D', k)}]; %#ok<AGROW>
                units = [units, {'kg/s', 'kg/s'}]; %#ok<AGROW>
                out = out + 2;
            end
            blocks{end + 1} = device; %#ok<AGROW>
            blocks{end + 1} = with_outputs(item([N 'Flow Rate Sensor (MA)'], sensor, {n2, n3}, {'L1', 'R1'}), out + (1:4), {'R2', 'R3', 'R4', 'L2'}); %#ok<AGROW>
            names = [names, arrayfun(@(j) sprintf('k%d_out%d', k, j), 1:4, 'UniformOutput', false)]; %#ok<AGROW>
            units = [units, flow_units]; %#ok<AGROW>
            out = out + 4;
            blocks{end + 1} = item([E 'Flow Resistance (MA)'], [{'delta_p_nominal', '10000', 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', '0.05', 'mdot_nominal_unit', 'kg/s'}, area('area', 1e-3)], {n3, b}, {'L1', 'R1'}); %#ok<AGROW>
            blocks{end + 1} = item([E 'Reservoir (MA)'], reservoir(c(4:6)), {b}, {'L1'}); %#ok<AGROW>
            blocks{end + 1} = with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {n2}, {'L1'}), out + (1:2), {'R1', 'R2'}); %#ok<AGROW>
            names = [names, {sprintf('k%d_p', k), sprintf('k%d_T', k)}]; %#ok<AGROW>
            units = [units, {'Pa', 'K'}]; %#ok<AGROW>
            out = out + 2;
            if k > 1
                blocks{end + 1} = item([E 'Infinite Flow Resistance (MA)'], {}, {sprintf('a%d', k - 1), a}, {'L1', 'R1'}); %#ok<AGROW>
            end
        end
        model.blocks = blocks';
        model.output_names = names;
        model.output_units = units;
    case 'MA4'
        % 작업 059e3a (동적): 저장조 n0 (1e5 Pa, 300 K, RH 0.6) → 압력 원천 (입력 u1, 등엔트로피) → n1
        % → 유동 저항 (1e4 Pa, 0.01 kg/s, 층류 비 0.1) → n2 → 체적실 1 (A n2, B n3, 0.1 m³) → 수분 분리기 (제거 비 0.5, 응결,
        % 1e4 Pa, 0.01 kg/s, 층류 비 0.1) → n4 → 체적실 2 (A n4, B n5) → 유량 원천 (부피, 실제 조건, 입력 u2, 등엔트로피) → n6
        % → 유량 센서 (ṁ, V̇ 실제, Φ, ṁ_w) → n7 → 저장조 (1e5 Pa, 310 K, RH 0.3). n6에 압력·온도 센서.
        % 체적실의 열 포트는 비운다 (단열). 부피 유량이 뒤집혀 원천, 분리기, 저항의 흐름이 모두 양방향이다.
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [2e3 5e3 0.5 0; 2e-3 0 0.5 0.3];
        % 층류 비 0.1과 부피 0.1 m³: 0 유량 근처의 체적실·저항 시간 상수가 0.1 s 정도다 (층류 비 1e-3이면
        % 1e-5 s로 굳어 ode89 기준해가 풀리지 않는다).
        p = struct('area_port', 1e-3, 'p0', 1e5, 'T0', 300, 'RH0', 0.6, 'dp_r', 1e4, 'mdot_r', 0.01, 'V', 0.1, ...
            'lam', 0.1, 'p1_0', 1.05e5, 'T1_0', 300, 'RH1_0', 0.5, 'p2_0', 1.05e5, 'T2_0', 305, 'RH2_0', 0.4, 'f_w', 0.5, ...
            'dp_s', 1e4, 'mdot_s', 0.01, 'p_out', 1e5, 'T_out', 310, 'RH_out', 0.3);
        model.p = p;
        ps = [E(1:end - 9) 'Sources/'];
        areas = [area('area_A', p.area_port), area('area_B', p.area_port)];
        chamber = @(nodes, p0, T0, RH0) item([E 'Constant Volume Chamber (MA)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'volume_unit', 'm^3'}, ...
            area('area_A', p.area_port), area('area_B', p.area_port), high('p_init', p0, 'Pa'), high('T_init', T0, 'K'), high('RH_init', RH0, '1')], nodes, {'L1', 'L2'});
        reservoir = @(pr, Tr, RHr) [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(pr), ...
            'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', num(Tr), 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num(RHr)}, area('area_A', p.area_port)];
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n0'}, {'R1'})
            item([E 'Reservoir (MA)'], reservoir(p.p0, p.T0, p.RH0), {'n0'}, {'L1'})
            with_input(item([ps 'Pressure Source (MA)'], areas, {'n0', 'n1'}, {'L1', 'R1'}), 1, 'L2')
            item([E 'Flow Resistance (MA)'], [{'delta_p_nominal', num(p.dp_r), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_r), 'mdot_nominal_unit', 'kg/s', 'laminar_fraction', num(p.lam)}, area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'})
            with_outputs(chamber({'n2', 'n3'}, p.p1_0, p.T1_0, p.RH1_0), [1 2], {'R1', 'R2'})
            with_outputs(item([E 'Moisture Separator (MA)'], [{'fraction_vapor_removed', num(p.f_w), 'vapor_condensed', 'true', 'delta_p_nominal', num(p.dp_s), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_s), 'mdot_nominal_unit', 'kg/s', 'laminar_fraction', num(p.lam)}, area('area', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'}), [3 4], {'L2', 'L3'})
            with_outputs(chamber({'n4', 'n5'}, p.p2_0, p.T2_0, p.RH2_0), [5 6], {'R1', 'R2'})
            with_input(item([ps 'Flow Rate Source (MA)'], [{'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.actual'}, areas], {'n5', 'n6'}, {'L1', 'R1'}), 2, 'L2')
            with_outputs(item([N 'Flow Rate Sensor (MA)'], {'volumetric_flow_measure', 'true', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.actual', 'energy_flow_measure', 'true', 'vapor_flow_measure', 'true'}, {'n6', 'n7'}, {'L1', 'R1'}), [7 8 9 10], {'R2', 'R3', 'R4', 'L2'})
            item([E 'Reservoir (MA)'], reservoir(p.p_out, p.T_out, p.RH_out), {'n7'}, {'L1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (MA)'], {'temperature', 'true'}, {'n6'}, {'L1'}), [11 12], {'R1', 'R2'})
            };
        model.output_widths = struct('F1', 9, 'F2', 9);
        model.output_names = {'W1', 'F1', 'W_s', 'D_s', 'W2', 'F2', 'mdot', 'qdot', 'phi', 'mdot_w', 'p6', 'T6'};
        model.output_units = {'kg/s', '1', 'kg/s', 'kg/s', 'kg/s', '1', 'kg/s', 'm^3/s', 'W', 'kg/s', 'Pa', 'K'};
    case 'MA5'
        % 작업 059e3b (동적): 물성 블록의 T_atm = 305 K (기본값이 아님, S 포트의 매개변수 연결 시험).
        % 저장조 n0 (1e5 Pa, 300 K, RH 0.4) → 유동 저항 (1e4 Pa, 0.01 kg/s, 층류 비 0.1) → n1 → 체적실 1 (A n1, B n2, 0.1 m³,
        % 상수 습기 원천: 수증기 1e-4 kg/s, 대기 온도) → n2 → 유동 저항 → n3 → 체적실 2 (A n3, 0.1 m³, 입력 습기 원천 S 포트 s).
        % s에 Moisture Source (입력 M = u1, T = u2, 액체에서 증발)와 Trace Gas Source (입력 u1, u2, 효과 없음).
        % M은 양과 음을 오간다 (더함과 뺌). 체적실의 열 포트는 비운다 (단열).
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [2e-4 0 0.5 0.3; 10 320 0.25 0];
        p = struct('area_port', 1e-3, 'p0', 1e5, 'T0', 300, 'RH0', 0.4, 'dp_r', 1e4, 'mdot_r', 0.01, 'V', 0.1, ...
            'lam', 0.1, 'p_init', 1e5, 'T_init', 300, 'RH_init', 0.5, 'M1', 1e-4, 'T_atm', 305);
        model.p = p;
        sources = [E(1:end - 9) 'Sources/Moisture & Trace Gas Sources/'];
        reservoir = [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p0), ...
            'reservoir_pressure_unit', 'Pa', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num(p.RH0)}, area('area_A', p.area_port)];
        resistance = [{'delta_p_nominal', num(p.dp_r), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_r), 'mdot_nominal_unit', 'kg/s', 'laminar_fraction', num(p.lam)}, area('area', p.area_port)];
        initial = [{'volume', num(p.V), 'volume_unit', 'm^3'}, high('p_init', p.p_init, 'Pa'), high('T_init', p.T_init, 'K'), high('RH_init', p.RH_init, '1')];
        chamber_1 = [{'num_ports', 'foundation.enum.num_ports.two', ...
            'moisture_trace_gas_source', 'foundation.enum.moisture_trace_gas_source.constant', ...
            'moisture_source_spec', 'foundation.enum.MoistureSourceSpec.WaterVapor', 'vapor_from_liquid', 'false', ...
            'moisture_mass_flow', num(p.M1), 'moisture_mass_flow_unit', 'kg/s', ...
            'moisture_temperature_spec', 'foundation.enum.temperature_spec.atmospheric'}, ...
            area('area_A', p.area_port), area('area_B', p.area_port), initial];
        chamber_2 = [{'num_ports', 'foundation.enum.num_ports.one', ...
            'moisture_trace_gas_source', 'foundation.enum.moisture_trace_gas_source.controlled'}, area('area_A', p.area_port), initial];
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct('T_atm', p.T_atm)), {'n0'}, {'R1'})
            item([E 'Reservoir (MA)'], reservoir, {'n0'}, {'L1'})
            item([E 'Flow Resistance (MA)'], resistance, {'n0', 'n1'}, {'L1', 'R1'})
            with_outputs(item([E 'Constant Volume Chamber (MA)'], chamber_1, {'n1', 'n2'}, {'L1', 'L2'}), [1 2], {'R1', 'R2'})
            item([E 'Flow Resistance (MA)'], resistance, {'n2', 'n3'}, {'L1', 'R1'})
            with_outputs(item([E 'Constant Volume Chamber (MA)'], chamber_2, {'n3', 's'}, {'L1', 'R4'}), [3 4], {'R1', 'R2'})
            with_input(item([sources 'Moisture Source (MA)'], {'source_type', 'foundation.enum.constant_controlled.controlled', ...
                'moisture_source_spec', 'foundation.enum.MoistureSourceSpec.WaterVapor', 'vapor_from_liquid', 'true'}, {'s'}, {'L1'}), [1 2], {'R1', 'R2'})
            with_input(item([sources 'Trace Gas Source (MA)'], {'source_type', 'foundation.enum.constant_controlled.controlled'}, {'s'}, {'L1'}), [1 2], {'R1', 'R2'})
            };
        model.output_widths = struct('F1', 9, 'F2', 9);
        model.output_names = {'W1', 'F1', 'W2', 'F2'};
        model.output_units = {'kg/s', '1', 'kg/s', '1'};
    case 'MA6'
        % 작업 059f (동적): 관 둘. 입력 압력 저장조 n0 (305 K, RH 0.8) → Pipe 1 (5 m, 벽 응결, 벽 → 열 저항 → 열 질량 285 K)
        % → n1 → Pipe 2 (2 m, 상수 습기 원천 2e-5 kg/s, 대기 온도, 열 포트는 비움) → n2 → 대기 저장조.
        % 입력 압력이 대기압 위아래를 오가서 흐름이 뒤집힌다. 관 포트: Pipe L1 A, L2 H, R1 B, R2 W, R3 F (S는 L3).
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [2e4 101325 0.25 0.3];
        p = struct('area_port', 1e-3, 'T0', 305, 'RH0', 0.8, 'L1', 5, 'L2', 2, 'Dh', 0.0357, 'p_init', 101325, ...
            'T_init', 300, 'RH_init', 0.6, 'R_th', 0.05, 'm_th', 2, 'c_th', 500, 'Tm0', 285, 'M2', 2e-5);
        model.p = p;
        initial = [high('p_init', p.p_init, 'Pa'), high('T_init', p.T_init, 'K'), high('RH_init', p.RH_init, '1')];
        pipe = @(len, extra) [{'length', num(len), 'length_unit', 'm', 'Dh', num(p.Dh), 'Dh_unit', 'm'}, area('area', p.area_port), extra, initial];
        pipe_1 = pipe(p.L1, {'wall_condensation', 'true'});
        pipe_2 = pipe(p.L2, {'moisture_trace_gas_source', 'foundation.enum.moisture_trace_gas_source.constant', ...
            'moisture_source_spec', 'foundation.enum.MoistureSourceSpec.WaterVapor', 'vapor_from_liquid', 'false', ...
            'moisture_mass_flow', num(p.M2), 'moisture_mass_flow_unit', 'kg/s', ...
            'moisture_temperature_spec', 'foundation.enum.temperature_spec.atmospheric'});
        inlet = [{'pressure_input', 'true', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num(p.RH0)}, area('area_A', p.area_port)];
        outlet = [{'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', '0.5'}, area('area_A', p.area_port)];
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (MA)'], inlet, {'n0'}, {'L1'}), 1, {'R1'})
            with_outputs(item([E 'Pipe (MA)'], pipe_1, {'n0', 'h1', 'n1'}, {'L1', 'L2', 'R1'}), [1 2], {'R2', 'R3'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high_thermal('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            with_outputs(item([E 'Pipe (MA)'], pipe_2, {'n1', 'n2'}, {'L1', 'R1'}), [3 4], {'R2', 'R3'})
            item([E 'Reservoir (MA)'], outlet, {'n2'}, {'L1'})
            };
        model.output_widths = struct('F1', 9, 'F2', 9);
        model.output_names = {'W1', 'F1', 'W2', 'F2'};
        model.output_units = {'kg/s', '1', 'kg/s', '1'};
    case 'MA7'
        % 작업 059f (동적): 기계 변환기 둘. 입력 압력 저장조 n0 (310 K, RH 0.5) → 유동 저항 → n1 = 병진 변환기
        % (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량, 입력 습기 원천 S 포트) → 유동 저항 → n2 = 회전 변환기
        % (음 방향, 각도 입력, 지정 환경 압력 1.5e5 Pa, 상수 습기 원천 5e-7 kg/s, 단열, 관성-감쇠기 축).
        % S 포트 s에 Moisture Source (입력 M = u2, T = u3). 포트: 병진 L1 A, L2 C, L3 H, L4 S, R1 R, R2 W, R3 F.
        % 회전 (각도 입력) L1 A, L2 q, L3 C, L4 R, R1 W, R2 F, R3 H.
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [3e4 1.2e5 0.5 0.3; 1e-6 1e-6 0.5 0; 0 330 0.5 0; 1 -1 0.25 0];
        p = struct('area_port', 1e-4, 'T0', 310, 'RH0', 0.5, 'dp_r', 1e4, 'mdot_r', 1e-3, 'lam', 0.1, ...
            'S', 1e-3, 'V1', 2e-5, 'x0', 0.01, 'p10', 1.2e5, 'T10', 300, 'RH10', 0.5, 'm', 1, 'k', 2e4, 'c', 20, ...
            'R_th', 2, 'm_th', 0.2, 'c_th', 500, 'Tm0', 300, ...
            'D', 2e-5, 'V2', 5e-5, 'p_env', 1.5e5, 'p20', 1.2e5, 'T20', 310, 'RH20', 0.4, 'M2', 5e-7, 'J', 1e-3, 'cr', 0.02);
        model.p = p;
        ME = 'Mechanical/';
        high_mech = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
        sources = [E(1:end - 9) 'Sources/Moisture & Trace Gas Sources/'];
        inlet = [{'pressure_input', 'true', 'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', num(p.RH0)}, area('area_A', p.area_port)];
        resistance = [{'delta_p_nominal', num(p.dp_r), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_r), 'mdot_nominal_unit', 'kg/s', 'laminar_fraction', num(p.lam)}, area('area', p.area_port)];
        translational = [{'length_init', num(p.x0), 'length_init_unit', 'm', 'dead_volume', num(p.V1), 'dead_volume_unit', 'm^3', ...
            'moisture_trace_gas_source', 'foundation.enum.moisture_trace_gas_source.controlled'}, ...
            area('interface_area', p.S), area('area_A', p.area_port), high('p_init', p.p10, 'Pa'), high('T_init', p.T10, 'K'), high('RH_init', p.RH10, '1')];
        rotational = [{'mech_orientation', 'foundation.enum.MechOrientationRotational.Negative', ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'volume_displacement', num(p.D), 'volume_displacement_unit', 'm^3/rad', ...
            'dead_volume', num(p.V2), 'dead_volume_unit', 'm^3', 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'environment_pressure', num(p.p_env), 'environment_pressure_unit', 'Pa', ...
            'moisture_trace_gas_source', 'foundation.enum.moisture_trace_gas_source.constant', ...
            'moisture_source_spec', 'foundation.enum.MoistureSourceSpec.WaterVapor', 'vapor_from_liquid', 'false', ...
            'moisture_mass_flow', num(p.M2), 'moisture_mass_flow_unit', 'kg/s', ...
            'moisture_temperature_spec', 'foundation.enum.temperature_spec.atmospheric'}, ...
            area('area_A', p.area_port), high('p_init', p.p20, 'Pa'), high('T_init', p.T20, 'K'), high('RH_init', p.RH20, '1')];
        model.blocks = {
            item([U 'Moist Air Properties (MA)'], properties_params(struct()), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (MA)'], inlet, {'n0'}, {'L1'}), 1, {'R1'})
            item([E 'Flow Resistance (MA)'], resistance, {'n0', 'n1'}, {'L1', 'R1'})
            with_outputs(item([E 'Translational Mechanical Converter (MA)'], translational, {'n1', 'gt', 'h1', 's', 'm1'}, {'L1', 'L2', 'L3', 'L4', 'R1'}), [1 2], {'R2', 'R3'})
            with_input(item([sources 'Moisture Source (MA)'], {'source_type', 'foundation.enum.constant_controlled.controlled', ...
                'moisture_source_spec', 'foundation.enum.MoistureSourceSpec.WaterVapor', 'vapor_from_liquid', 'false'}, {'s'}, {'L1'}), [2 3], {'R1', 'R2'})
            item([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high_mech('v', 0, 'm/s')], {'m1'}, {'L1'})
            item([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high_mech('x', 0, 'm')], {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gt'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high_thermal('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Flow Resistance (MA)'], resistance, {'n1', 'n2'}, {'L1', 'R1'})
            with_outputs(with_input(item([E 'Rotational Mechanical Converter (MA)'], rotational, {'n2', 'gr', 'sh'}, {'L1', 'L3', 'L4'}), 4, {'L2'}), [3 4], {'R1', 'R2'})
            item([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high_mech('w', 0, 'rad/s')], {'sh'}, {'L1'})
            item([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.cr)}, {'sh', 'gr'}, {'L1', 'R1'})
            item([ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, {'L1'})
            };
        model.output_widths = struct('F1', 9, 'F2', 9);
        model.output_names = {'W1', 'F1', 'W2', 'F2'};
        model.output_units = {'kg/s', '1', 'kg/s', '1'};
    otherwise
        error('unknown model %s', name);
end
end

function params = properties_params(overrides)
% Moist Air Properties (MA) 블록의 매개변수: 표 원자료 9개 (CSV)와 스칼라 (기본값 또는 overrides).
tables = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'moist_air_tables.csv'));
vector = @(k) mat2str(tables(:, k), 17);
scalars = struct('R_a', 287.047, 'R_w', 461.523, 'D_w', 25e-6, 'p_min', 1000, 'T_min', 216.6, 'T_max', 623.15, ...
    'p_atm', 101325, 'T_atm', 293.15);
fields = fieldnames(overrides);
for k = 1:numel(fields)
    scalars.(fields{k}) = overrides.(fields{k});
end
num = @(value) num2str(value, 17);
params = {'T_TLU', vector(1), 'T_TLU_unit', 'K', 'p_ws_TLU', vector(2), 'p_ws_TLU_unit', 'Pa', ...
    'h_w_vap_TLU', vector(3), 'h_w_vap_TLU_unit', 'J/kg', 'h_a_TLU', vector(4), 'h_a_TLU_unit', 'J/kg', ...
    'h_w_TLU', vector(5), 'h_w_TLU_unit', 'J/kg', 'mu_a_TLU', vector(6), 'mu_a_TLU_unit', 'Pa*s', ...
    'mu_w_TLU', vector(7), 'mu_w_TLU_unit', 'Pa*s', 'k_a_TLU', vector(8), 'k_a_TLU_unit', 'W/(m*K)', ...
    'k_w_TLU', vector(9), 'k_w_TLU_unit', 'W/(m*K)', ...
    'R_a', num(scalars.R_a), 'R_a_unit', 'J/(kg*K)', 'R_w', num(scalars.R_w), 'R_w_unit', 'J/(kg*K)', ...
    'D_w', num(scalars.D_w), 'D_w_unit', 'm^2/s', 'p_min', num(scalars.p_min), 'p_min_unit', 'Pa', ...
    'T_min', num(scalars.T_min), 'T_min_unit', 'K', 'T_max', num(scalars.T_max), 'T_max_unit', 'K', ...
    'p_atm', num(scalars.p_atm), 'p_atm_unit', 'Pa', 'T_atm', num(scalars.T_atm), 'T_atm_unit', 'K'};
end

function entry = item(lib, params, ports, handles)
entry = struct('lib', lib, 'params', {params}, 'ports', {ports}, 'handles', {handles}, ...
    'input', 0, 'input_handle', '', 'outputs', [], 'output_handles', {{}});
end

function entry = with_input(entry, indices, handles)
% indices: 입력 신호 번호 (여러 개 가능), handles: 같은 순서의 입력 핸들 이름 (문자열 또는 셀 배열).
entry.input = indices;
if ischar(handles)
    handles = {handles};
end
entry.input_handle = handles;
end

function entry = with_outputs(entry, indices, handles)
entry.outputs = indices;
entry.output_handles = handles;
end
