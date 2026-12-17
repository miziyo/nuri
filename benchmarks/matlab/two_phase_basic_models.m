function model = two_phase_basic_models(name)
% 작업 059g1: 2상 유체 기본 망 시험 모델의 매개변수와 Simscape 블록 목록.
% 블록 항목의 꼴은 moist_air_basic_models.m과 같다 (lib, params, ports, handles, input, outputs).
% 출력 번호는 Nuri 망의 출력 순서 (부품을 더한 순서)와 같다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 모든 모델에 Two-Phase Fluid Properties (2P) 블록을 둔다. 표 원자료는 benchmarks/data/two_phase_water_tables.csv
% (Nuri가 IAPWS-IF97로 만든 물 표)다. 체적실 시작값은 매개변수다. 열 질량의 시작값은 High 목표로 둔다. 모든 매개변수를 SI 단위로 적는다.
% 2상 유체 블록 포트: 저장조 L1 A. 체적실 L1 A, L2 H, R1 B (3포트: R2 C). 국부 조임 L1 A, L2 AR, R1 B.
% 유동 저항 L1 A, R1 B. 유량 센서 L1 A, R1 B, 출력 R2 M, R3 V, R4 Φ (켠 것만 차례로).
% 압력·온도·내부 에너지 센서 L1 A (차이: R1 B), 켠 출력이 R에 차례로 붙는다. 물성 블록 R1 A.

E = 'Two-Phase Fluid/Elements/';
N = 'Two-Phase Fluid/Sensors/';
U = 'Two-Phase Fluid/Utilities/';
H = 'Thermal/Thermal Elements/';
TS = 'Thermal/Thermal Sources/';
num = @(value) num2str(value, 17);
high_thermal = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
area = @(name, value) {name, num(value), [name '_unit'], 'm^2'};
reservoir_energy = @(spec) {'energy_spec', ['foundation.enum.ReservoirEnergySpec2P.' spec]};
specified_pressure = @(value) {'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Specified', 'pressure_atmospheric', 'false', 'reservoir_pressure', num(value), 'reservoir_pressure_unit', 'Pa'};
chamber_energy = @(spec) {'energy_spec', ['foundation.enum.energy_spec.' spec]};
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-13';
model.output_widths = struct();
switch name
    case 'P1'
        % 에너지 지정 확인 (정적): 유량이 0인 저장조 10개와 막은 체적실 5개 (무한 저항으로 이어 물성 블록 하나를
        % 같이 씀)의 온도와 내부 에너지를 센서로 잰다. 저장조 열: 압력 [Pa] (NaN = 대기), 지정, 값.
        model.t_end = 0.1;
        model.n_out = 3;
        model.inputs = zeros(0, 4);
        reservoirs = {
            1e5, 'Temperature', 'reservoir_temperature', 300, 'K'
            2e5, 'Temperature', 'reservoir_temperature', 450, 'K'
            5e5, 'Quality', 'reservoir_quality', 0.3, '1'
            3e5, 'VoidFraction', 'reservoir_void_fraction', 0.9, '1'
            1e6, 'Enthalpy', 'reservoir_enthalpy', 1.2e6, 'J/kg'
            1e5, 'Enthalpy', 'reservoir_enthalpy', 3.0e6, 'J/kg'
            2e5, 'InternalEnergy', 'reservoir_internal_energy', 5e5, 'J/kg'
            4e5, 'Subcooling', 'reservoir_subcooling', 15, 'K'
            1.5e5, 'Superheating', 'reservoir_superheating', 30, 'K'
            NaN, 'Temperature', 'reservoir_temperature', 373, 'K'
            };
        chambers = {
            1e5, 'temperature', 'T_init', 350, 'K'
            3e5, 'quality', 'x_init', 0.6, '1'
            1e5, 'void_fraction', 'alpha_init', 0.2, '1'
            2e5, 'enthalpy', 'h_init', 2.9e6, 'J/kg'
            1e6, 'internal_energy', 'u_init', 1e6, 'J/kg'
            };
        model.reservoirs = reservoirs;
        model.chambers = chambers;
        blocks = {item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'r1'}, {'R1'})};
        names = {};
        units = {};
        output = 0;
        sensor = {'pressure', 'false', 'temperature', 'true', 'internal_energy', 'true'};
        for k = 1:size(reservoirs, 1)
            node = sprintf('r%d', k);
            if isnan(reservoirs{k, 1})
                pressure = {};
            else
                pressure = specified_pressure(reservoirs{k, 1});
            end
            energy = [reservoir_energy(reservoirs{k, 2}), {reservoirs{k, 3}, num(reservoirs{k, 4}), [reservoirs{k, 3} '_unit'], reservoirs{k, 5}}];
            blocks{end + 1, 1} = item([E 'Reservoir (2P)'], [pressure, energy, area('area_A', 1e-3)], {node}, {'L1'}); %#ok<AGROW>
            blocks{end + 1, 1} = with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], sensor, {node}, {'L1'}), [output + 1, output + 2], {'R1', 'R2'}); %#ok<AGROW>
            output = output + 2;
            names = [names, {sprintf('T_r%d', k), sprintf('u_r%d', k)}]; %#ok<AGROW>
            units = [units, {'K', 'J/kg'}]; %#ok<AGROW>
            if k > 1
                blocks{end + 1, 1} = item([E 'Infinite Flow Resistance (2P)'], {}, {sprintf('r%d', k - 1), node}, {'L1', 'R1'}); %#ok<AGROW>
            end
        end
        for k = 1:size(chambers, 1)
            node = sprintf('c%d', k);
            energy = [chamber_energy(chambers{k, 2}), {chambers{k, 3}, num(chambers{k, 4}), [chambers{k, 3} '_unit'], chambers{k, 5}}];
            blocks{end + 1, 1} = item([E 'Constant Volume Chamber (2P)'], [{'volume', '0.001', 'volume_unit', 'm^3', 'p_init', num(chambers{k, 1}), 'p_init_unit', 'Pa'}, energy, area('area_A', 1e-3)], {node, sprintf('h%d', k)}, {'L1', 'L2'}); %#ok<AGROW>
            blocks{end + 1, 1} = item([E 'Cap (2P)'], {}, {node}, {'L1'}); %#ok<AGROW>
            blocks{end + 1, 1} = with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], sensor, {node}, {'L1'}), [output + 1, output + 2], {'R1', 'R2'}); %#ok<AGROW>
            output = output + 2;
            names = [names, {sprintf('T_c%d', k), sprintf('u_c%d', k)}]; %#ok<AGROW>
            units = [units, {'K', 'J/kg'}]; %#ok<AGROW>
            if k == 1
                previous = sprintf('r%d', size(reservoirs, 1));
            else
                previous = sprintf('c%d', k - 1);
            end
            blocks{end + 1, 1} = item([E 'Infinite Flow Resistance (2P)'], {}, {previous, node}, {'L1', 'R1'}); %#ok<AGROW>
        end
        model.blocks = blocks;
        model.output_names = names;
        model.output_units = units;
    case 'P3'
        % 059g3 원천 확인 (정적): 원천 가지 9개. 가지 k: 저장조 a_k → 유량 센서 (ṁ, Φ) → s_k → 원천 → b_k
        % → (압력 원천이면) 유동 저항 (K₂) → c_k → 저장조. 유량 원천은 b_k에 저장조를 바로 단다.
        % 가지끼리는 무한 저항으로 이어 물성 블록 하나를 같이 쓴다. 저장조 칸: {압력 [Pa], 지정, 매개변수, 값, 단위}.
        % 원천 칸: 종류 ('pressure', 'mass', 'volumetric'), 값 (Δp [Pa], ṁ [kg/s], V [m³/s]), 일률 ('isentropic', 'none'), 면적 B [m²].
        % 저항 칸: {Δp_nom [Pa], ṁ_nom [kg/s]} (압력 원천만).
        model.t_end = 0.1;
        model.n_out = 3;
        model.inputs = zeros(0, 4);
        branches = {
            {1e5, 'Temperature', 'reservoir_temperature', 300, 'K'}, 'pressure', 2e5, 'isentropic', 2e-3, {1e5, 0.005}, {2e5, 'Temperature', 'reservoir_temperature', 300, 'K'}
            {2e5, 'Quality', 'reservoir_quality', 0.5, '1'}, 'pressure', 5e4, 'isentropic', 1e-3, {1e5, 0.005}, {4e5, 'Temperature', 'reservoir_temperature', 350, 'K'}
            {1.5e5, 'Superheating', 'reservoir_superheating', 30, 'K'}, 'pressure', 1e5, 'none', 1e-3, {5e4, 0.003}, {2e5, 'Superheating', 'reservoir_superheating', 10, 'K'}
            {2e5, 'Superheating', 'reservoir_superheating', 20, 'K'}, 'mass', 0.01, 'isentropic', 5e-4, {}, {5e5, 'Superheating', 'reservoir_superheating', 10, 'K'}
            {3e5, 'Quality', 'reservoir_quality', 0.3, '1'}, 'mass', -0.005, 'isentropic', 1e-3, {}, {1e5, 'Quality', 'reservoir_quality', 0.8, '1'}
            {1e5, 'Temperature', 'reservoir_temperature', 300, 'K'}, 'volumetric', 1e-5, 'isentropic', 1e-3, {}, {3e5, 'Temperature', 'reservoir_temperature', 320, 'K'}
            {2e5, 'Quality', 'reservoir_quality', 0.4, '1'}, 'volumetric', -2e-3, 'isentropic', 1e-3, {}, {1.5e5, 'Quality', 'reservoir_quality', 0.6, '1'}
            {3e5, 'Quality', 'reservoir_quality', 0.7, '1'}, 'volumetric', 2e-3, 'none', 1e-3, {}, {2e5, 'Quality', 'reservoir_quality', 0.2, '1'}
            {1e5, 'Temperature', 'reservoir_temperature', 350, 'K'}, 'mass', 0.02, 'none', 1e-3, {}, {4e5, 'Temperature', 'reservoir_temperature', 300, 'K'}
            };
        model.branches = branches;
        blocks = {item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'a1'}, {'R1'})};
        names = {};
        units = {};
        S = 'Two-Phase Fluid/Sources/';
        reservoir = @(spec, node) item([E 'Reservoir (2P)'], [specified_pressure(spec{1}), reservoir_energy(spec{2}), {spec{3}, num(spec{4}), [spec{3} '_unit'], spec{5}}, area('area_A', 1e-3)], {node}, {'L1'});
        for k = 1:size(branches, 1)
            a = sprintf('a%d', k);
            s = sprintf('s%d', k);
            b = sprintf('b%d', k);
            c = sprintf('c%d', k);
            blocks{end + 1, 1} = reservoir(branches{k, 1}, a); %#ok<AGROW>
            blocks{end + 1, 1} = with_outputs(item([N 'Flow Rate Sensor (2P)'], {}, {a, s}, {'L1', 'R1'}), [2 * k - 1, 2 * k], {'R2', 'R3'}); %#ok<AGROW>
            power = {'power_spec', ['foundation.enum.power_spec.' branches{k, 4}]};
            areas = [area('area_A', 1e-3), area('area_B', branches{k, 5})];
            constant = {'source_type', 'foundation.enum.constant_controlled.constant'};
            switch branches{k, 2}
                case 'pressure'
                    source = item([S 'Pressure Source (2P)'], [constant, {'pressure_differential', num(branches{k, 3}), 'pressure_differential_unit', 'Pa'}, power, areas], {s, b}, {'L1', 'R1'});
                case 'mass'
                    source = item([S 'Flow Rate Source (2P)'], [constant, {'mass_flow', num(branches{k, 3}), 'mass_flow_unit', 'kg/s'}, power, areas], {s, b}, {'L1', 'R1'});
                case 'volumetric'
                    source = item([S 'Flow Rate Source (2P)'], [constant, {'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric', 'volumetric_flow', num(branches{k, 3}), 'volumetric_flow_unit', 'm^3/s'}, power, areas], {s, b}, {'L1', 'R1'});
            end
            blocks{end + 1, 1} = source; %#ok<AGROW>
            if strcmp(branches{k, 2}, 'pressure')
                resistance = branches{k, 6};
                blocks{end + 1, 1} = item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(resistance{1}), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(resistance{2}), 'mdot_nominal_unit', 'kg/s'}, area('area', 1e-3)], {b, c}, {'L1', 'R1'}); %#ok<AGROW>
                blocks{end + 1, 1} = reservoir(branches{k, 7}, c); %#ok<AGROW>
            else
                blocks{end + 1, 1} = reservoir(branches{k, 7}, b); %#ok<AGROW>
            end
            if k > 1
                blocks{end + 1, 1} = item([E 'Infinite Flow Resistance (2P)'], {}, {sprintf('a%d', k - 1), a}, {'L1', 'R1'}); %#ok<AGROW>
            end
            names = [names, {sprintf('mdot_%d', k), sprintf('phi_%d', k)}]; %#ok<AGROW>
            units = [units, {'kg/s', 'W'}]; %#ok<AGROW>
        end
        model.blocks = blocks;
        model.output_names = names;
        model.output_units = units;
    case 'TP1'
        % 끓음 (flash). 저장조 n0 (지정 2 MPa, 480 K 과냉 액체) → 가변 국부 조임 (면적 u1) → 2포트 체적실
        % (A n1, B n2, 열 h, 시작 1.3e5 Pa, 건도 0.2) → 유동 저항 (K₂) → n3 → 유량 센서 (ṁ, V̇, Φ) → n4 → 저장조 (대기, 293.15 K).
        % 체적실은 건도 0.17~0.2의 혼합물에 머문다 (포화 액체 근처에서는 ode89 기준해가 매우 느려진다).
        % h → 열 저항 → 열 질량 hm. n2에 막음, n4–n0에 무한 저항.
        % 센서: n1 압력·온도·내부 에너지, n0–n2 차이 (압력, 온도, 내부 에너지), n0 게이지 압력.
        model.t_end = 4;
        model.inputs = [1.5e-7 3e-7 0.5 0.3];
        p = struct('area_port', 1e-3, 'S_max', 1e-6, 'p0', 2e6, 'T0', 480, 'V', 1e-3, 'pc0', 1.3e5, 'xc0', 0.2, ...
            'tau', 0.1, 'dp', 5e4, 'mdot', 0.01, 'R_th', 0.5, 'm_th', 0.5, 'c_th', 500, 'Tm0', 390);
        model.p = p;
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Temperature'), {'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            with_input(item([E 'Local Restriction (2P)'], [area('max_area', p.S_max), area('area', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'}), 1, {'L2'})
            item([E 'Constant Volume Chamber (2P)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'volume_unit', 'm^3', 'time_constant', num(p.tau), 'time_constant_unit', 's'}, area('area_A', p.area_port), area('area_B', p.area_port), {'p_init', num(p.pc0), 'p_init_unit', 'Pa', 'x_init', num(p.xc0)}, chamber_energy('quality')], {'n1', 'n2', 'h'}, {'L1', 'R1', 'L2'})
            item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(p.dp), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n2', 'n3'}, {'L1', 'R1'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {'volumetric_flow_measure', 'true'}, {'n3', 'n4'}, {'L1', 'R1'}), [1 2 3], {'R2', 'R3', 'R4'})
            item([E 'Reservoir (2P)'], area('area_A', p.area_port), {'n4'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high_thermal('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n1'}, {'L1'}), [4 5 6], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'reference', 'foundation.enum.MeasurementReference.difference', 'temperature', 'true', 'internal_energy', 'true'}, {'n0', 'n2'}, {'L1', 'R1'}), [7 8 9], {'R2', 'R3', 'R4'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'pressure_spec', 'foundation.enum.PressureMeasementSpec.Gauge'}, {'n0'}, {'L1'}), 10, {'R1'})
            item([E 'Cap (2P)'], {}, {'n2'}, {'L1'})
            item([E 'Infinite Flow Resistance (2P)'], {}, {'n4', 'n0'}, {'L1', 'R1'})
            };
        model.output_names = {'mdot', 'qdot', 'phi', 'p1', 'T1', 'u1', 'dp02', 'dT02', 'du02', 'p0g'};
        model.output_units = {'kg/s', 'm^3/s', 'W', 'Pa', 'K', 'J/kg', 'Pa', 'K', 'J/kg', 'Pa'};
    case 'TP2'
        % 응축. 저장조 n0 (지정 3e5 Pa, 과열 20 K 증기) → 고정 국부 조임 (2e-5 m²) → 3포트 체적실
        % (A n1, B n2, C n5, 열 h, 시작 2.5e5 Pa, 425 K 증기, τ 0.05 s). h → 열 저항 → 온도 원천 s (입력 u1) → 기준.
        % B: n2 → 유동 저항 (v_nom > 0) → n3 → 유량 센서 (ṁ, V̇, Φ) → n4 → 저장조 (대기, 엔탈피 2.0e6 J/kg).
        % C: n5 → 유동 저항 (K₂) → n6 → 저장조 (지정 1.5e5 Pa, 기공률 0.95).
        % 센서: n2 압력·온도·내부 에너지 (체적실 B 포트, 나가는 흐름의 상태), n1 게이지 압력.
        model.t_end = 4;
        model.inputs = [40 340 0.25 0];
        p = struct('area_port', 1e-3, 'p0', 3e5, 'SH0', 20, 'S_R', 2e-5, 'V', 2e-3, 'pc0', 2.5e5, 'Tc0', 425, ...
            'tau', 0.05, 'R_th', 0.005, 'dp_B', 2e4, 'mdot_B', 0.005, 'v_B', 0.7, 'h_out', 2.0e6, ...
            'dp_C', 5e4, 'mdot_C', 0.002, 'p_C', 1.5e5, 'alpha_C', 0.95);
        model.p = p;
        TR = 'Thermal/Thermal Elements/Thermal Reference';
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Superheating'), {'reservoir_superheating', num(p.SH0), 'reservoir_superheating_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            item([E 'Local Restriction (2P)'], [{'restriction_type', 'foundation.enum.restriction_type.fixed'}, area('restriction_area', p.S_R), area('area', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'})
            item([E 'Constant Volume Chamber (2P)'], [{'num_ports', 'foundation.enum.num_ports.three', 'volume', num(p.V), 'volume_unit', 'm^3', 'time_constant', num(p.tau), 'time_constant_unit', 's'}, area('area_A', p.area_port), area('area_B', p.area_port), area('area_C', p.area_port), {'p_init', num(p.pc0), 'p_init_unit', 'Pa', 'T_init', num(p.Tc0), 'T_init_unit', 'K'}, chamber_energy('temperature')], {'n1', 'n2', 'n5', 'h'}, {'L1', 'R1', 'R2', 'L2'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 's'}, {'L1', 'R1'})
            with_input(item([TS 'Controlled Temperature Source'], {}, {'s', 'g'}, {'L1', 'R2'}), 1, {'R1'})
            item(TR, {}, {'g'}, {'L1'})
            item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(p.dp_B), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_B), 'mdot_nominal_unit', 'kg/s', 'v_nominal', num(p.v_B), 'v_nominal_unit', 'm^3/kg'}, area('area', p.area_port)], {'n2', 'n3'}, {'L1', 'R1'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {'volumetric_flow_measure', 'true'}, {'n3', 'n4'}, {'L1', 'R1'}), [1 2 3], {'R2', 'R3', 'R4'})
            item([E 'Reservoir (2P)'], [reservoir_energy('Enthalpy'), {'reservoir_enthalpy', num(p.h_out), 'reservoir_enthalpy_unit', 'J/kg'}, area('area_A', p.area_port)], {'n4'}, {'L1'})
            item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(p.dp_C), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_C), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n5', 'n6'}, {'L1', 'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p_C), reservoir_energy('VoidFraction'), {'reservoir_void_fraction', num(p.alpha_C)}, area('area_A', p.area_port)], {'n6'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n2'}, {'L1'}), [4 5 6], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'pressure_spec', 'foundation.enum.PressureMeasementSpec.Gauge'}, {'n1'}, {'L1'}), 7, {'R1'})
            };
        model.output_names = {'mdot', 'qdot', 'phi', 'p2', 'T2', 'u2', 'p1g'};
        model.output_units = {'kg/s', 'm^3/s', 'W', 'Pa', 'K', 'J/kg', 'Pa'};
    case 'P2'
        % 059g2 물성 센서 확인 (정적): 유량이 0인 저장조 6개 (무한 저항으로 이어 물성 블록 하나를 같이 씀)마다
        % 물성 센서 묶음 (property_sensor_blocks, 출력 23개)을 붙인다. 저장조 열: 압력 [Pa] (NaN = 대기), 지정, 값.
        model.t_end = 0.1;
        model.n_out = 3;
        model.inputs = zeros(0, 4);
        reservoirs = {
            2e6, 'Temperature', 'reservoir_temperature', 480, 'K'
            5e5, 'Quality', 'reservoir_quality', 0.3, '1'
            3e5, 'VoidFraction', 'reservoir_void_fraction', 0.9, '1'
            1e6, 'Quality', 'reservoir_quality', 0.05, '1'
            1.5e5, 'Superheating', 'reservoir_superheating', 30, 'K'
            NaN, 'Temperature', 'reservoir_temperature', 300, 'K'
            };
        model.reservoirs = reservoirs;
        blocks = {item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'r1'}, {'R1'})};
        names = {};
        units = {};
        output = 0;
        for k = 1:size(reservoirs, 1)
            node = sprintf('r%d', k);
            if isnan(reservoirs{k, 1})
                pressure = {};
            else
                pressure = specified_pressure(reservoirs{k, 1});
            end
            energy = [reservoir_energy(reservoirs{k, 2}), {reservoirs{k, 3}, num(reservoirs{k, 4}), [reservoirs{k, 3} '_unit'], reservoirs{k, 5}}];
            blocks{end + 1, 1} = item([E 'Reservoir (2P)'], [pressure, energy, area('area_A', 1e-3)], {node}, {'L1'}); %#ok<AGROW>
            [sensor_blocks, sensor_names, sensor_units] = property_sensor_blocks(node, output, sprintf('_r%d', k));
            blocks = [blocks; sensor_blocks]; %#ok<AGROW>
            names = [names, sensor_names]; %#ok<AGROW>
            units = [units, sensor_units]; %#ok<AGROW>
            output = output + numel(sensor_names);
            if k > 1
                blocks{end + 1, 1} = item([E 'Infinite Flow Resistance (2P)'], {}, {sprintf('r%d', k - 1), node}, {'L1', 'R1'}); %#ok<AGROW>
            end
        end
        model.blocks = blocks;
        model.output_names = names;
        model.output_units = units;
    case 'TP3'
        % 059g2: TP2 망 (응축, 절점 n2의 ũ가 1.04에서 0.28까지)에 n2의 물성 센서 묶음을 더한다. 출력 1~7은 TP2와 같고
        % 8~30은 property_sensor_blocks의 순서다.
        model = two_phase_basic_models('TP2');
        model.name = name;
        [sensor_blocks, sensor_names, sensor_units] = property_sensor_blocks('n2', numel(model.output_names), '');
        model.blocks = [model.blocks; sensor_blocks];
        model.output_names = [model.output_names, sensor_names];
        model.output_units = [model.output_units, sensor_units];
    case 'TP4'
        % 059g3 끓이개. 저장조 n0 (지정 1e5 Pa, 300 K 액체) → 압력 원천 (입력 u1 Δp, 등엔트로피, A 1e-3, B 2e-3 m²) → n1
        % → 유동 저항 (K₂) → 2포트 체적실 (A n2, B n3, 열 h, 시작 3e5 Pa, 건도 0.3) → 부피 유량 원천 (입력 u3, 등엔트로피)
        % → n4 → 유량 센서 (ṁ, Φ) → n5 → 저장조 (대기, 300 K). h → 열 저항 → 온도 원천 s (입력 u2) → 기준.
        % 체적실 압력이 펌프 출구 압력보다 높아지는 구간에서 펌프로 역류한다 (일률의 ṁ < 0 가지).
        % 센서: n3 압력·온도·내부 에너지, n1 압력·온도·내부 에너지.
        model.t_end = 4;
        model.inputs = [0.5e5 2.5e5 0.5 0; 30 470 0.25 0; 1e-3 2e-3 0.5 0.5];
        model.input_units = {'Pa', '', ''};
        p = struct('area_port', 1e-3, 'area_pump_B', 2e-3, 'p0', 1e5, 'T0', 300, 'dp', 1e5, 'mdot', 0.005, 'V', 5e-3, ...
            'pc0', 3e5, 'xc0', 0.3, 'tau', 0.1, 'R_th', 0.01, 'T_out', 300);
        model.p = p;
        TR = 'Thermal/Thermal Elements/Thermal Reference';
        S = 'Two-Phase Fluid/Sources/';
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Temperature'), {'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            with_input(item([S 'Pressure Source (2P)'], [{'pressure_differential_unit', 'Pa'}, area('area_A', p.area_port), area('area_B', p.area_pump_B)], {'n0', 'n1'}, {'L1', 'R1'}), 1, {'L2'})
            item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(p.dp), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'})
            item([E 'Constant Volume Chamber (2P)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'volume_unit', 'm^3', 'time_constant', num(p.tau), 'time_constant_unit', 's'}, area('area_A', p.area_port), area('area_B', p.area_port), {'p_init', num(p.pc0), 'p_init_unit', 'Pa', 'x_init', num(p.xc0)}, chamber_energy('quality')], {'n2', 'n3', 'h'}, {'L1', 'R1', 'L2'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 's'}, {'L1', 'R1'})
            with_input(item([TS 'Controlled Temperature Source'], {}, {'s', 'g'}, {'L1', 'R2'}), 2, {'R1'})
            item(TR, {}, {'g'}, {'L1'})
            with_input(item([S 'Flow Rate Source (2P)'], [{'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'}), 3, {'L2'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {}, {'n4', 'n5'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Reservoir (2P)'], [reservoir_energy('Temperature'), {'reservoir_temperature', num(p.T_out), 'reservoir_temperature_unit', 'K'}, area('area_A', p.area_port)], {'n5'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n3'}, {'L1'}), [3 4 5], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n1'}, {'L1'}), [6 7 8], {'R1', 'R2', 'R3'})
            };
        model.output_names = {'mdot', 'phi', 'p3', 'T3', 'u3', 'p1', 'T1', 'u1'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'J/kg', 'Pa', 'K', 'J/kg'};
    case 'TP5'
        % 059g3 응축과 주입. 저장조 n0 (지정 2e5 Pa, 과열 20 K 증기) → 압력 원천 (상수 5e4 Pa, 일률 없음) → n1
        % → 유동 저항 (Δp_nom 5e4 Pa, ṁ_nom 0.003 kg/s) → 3포트 체적실 (A n2, B n3, C n6, 열 h, 시작 2.5e5 Pa, 420 K 증기).
        % h → 열 저항 → 온도 원천 s (입력 u1) → 기준.
        % B: n3 → 질량 유량 원천 (입력 u2, 등엔트로피, A 1e-3, B 5e-4 m², 흐름이 뒤집힘) → n4 → 유량 센서 (ṁ, Φ) → n7
        % → 저장조 (지정 2e5 Pa, 건도 0.5). C: n6 → 부피 유량 원천 (B n6, A n5, 상수 −2e-4 m³/s, 일률 없음) → 저장조 (지정 1.5e5 Pa, 350 K).
        % 음의 부피 유량은 B에서 A로 흘러 체적실 유체를 뺀다 (ṁ = V/v_outA). 센서: n3, n6 압력·온도·내부 에너지.
        % 유량이 작으면 (ṁ ~ 포트 전도 항 G) 부피 유량 식의 해가 둘일 수 있어 큰 부피 유량을 쓴다.
        model.t_end = 4;
        model.inputs = [30 395 0.25 0; 0.003 0.001 0.5 0.3];
        p = struct('area_port', 1e-3, 'area_source_B', 5e-4, 'p0', 2e5, 'SH0', 20, 'dp_source', 5e4, 'dp_R', 5e4, 'mdot_R', 0.003, 'V', 2e-3, ...
            'pc0', 2.5e5, 'Tc0', 420, 'tau', 0.1, 'R_th', 0.02, 'p_out', 2e5, 'x_out', 0.5, 'V_vent', -2e-4, 'p_liq', 1.5e5, 'T_liq', 350);
        model.p = p;
        TR = 'Thermal/Thermal Elements/Thermal Reference';
        S = 'Two-Phase Fluid/Sources/';
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Superheating'), {'reservoir_superheating', num(p.SH0), 'reservoir_superheating_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            item([S 'Pressure Source (2P)'], [{'source_type', 'foundation.enum.constant_controlled.constant', 'pressure_differential', num(p.dp_source), 'pressure_differential_unit', 'Pa', 'power_spec', 'foundation.enum.power_spec.none'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'})
            item([E 'Flow Resistance (2P)'], [{'delta_p_nominal', num(p.dp_R), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_R), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'})
            item([E 'Constant Volume Chamber (2P)'], [{'num_ports', 'foundation.enum.num_ports.three', 'volume', num(p.V), 'volume_unit', 'm^3', 'time_constant', num(p.tau), 'time_constant_unit', 's'}, area('area_A', p.area_port), area('area_B', p.area_port), area('area_C', p.area_port), {'p_init', num(p.pc0), 'p_init_unit', 'Pa', 'T_init', num(p.Tc0), 'T_init_unit', 'K'}, chamber_energy('temperature')], {'n2', 'n3', 'n6', 'h'}, {'L1', 'R1', 'R2', 'L2'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 's'}, {'L1', 'R1'})
            with_input(item([TS 'Controlled Temperature Source'], {}, {'s', 'g'}, {'L1', 'R2'}), 1, {'R1'})
            item(TR, {}, {'g'}, {'L1'})
            with_input(item([S 'Flow Rate Source (2P)'], [area('area_A', p.area_port), area('area_B', p.area_source_B)], {'n3', 'n4'}, {'L1', 'R1'}), 2, {'L2'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {}, {'n4', 'n7'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p_out), reservoir_energy('Quality'), {'reservoir_quality', num(p.x_out)}, area('area_A', p.area_port)], {'n7'}, {'L1'})
            item([S 'Flow Rate Source (2P)'], [{'source_type', 'foundation.enum.constant_controlled.constant', 'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric', 'volumetric_flow', num(p.V_vent), 'volumetric_flow_unit', 'm^3/s', 'power_spec', 'foundation.enum.power_spec.none'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n5', 'n6'}, {'L1', 'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p_liq), reservoir_energy('Temperature'), {'reservoir_temperature', num(p.T_liq), 'reservoir_temperature_unit', 'K'}, area('area_A', p.area_port)], {'n5'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n3'}, {'L1'}), [3 4 5], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n6'}, {'L1'}), [6 7 8], {'R1', 'R2', 'R3'})
            };
        model.output_names = {'mdot', 'phi', 'p3', 'T3', 'u3', 'p6', 'T6', 'u6'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'J/kg', 'Pa', 'K', 'J/kg'};
    case 'TP6'
        % 059h 관 둘. 저장조 n0 (지정 2e5 Pa, 건도 0.6) → 압력 원천 (입력 u1 Δp, 일률 없음) → n1 → 유량 센서 (ṁ, Φ) → n2
        % → Pipe 1 (3 m, 벽 h1 → 열 저항 → 온도 원천 s (입력 u2)) → n3 → Pipe 2 (2 m, 관성, 열 포트 비움) → n4
        % → 저장조 (지정 2e5 Pa, 건도 0.3). 흐름이 뒤집힌다. 관 포트: L1 A, L2 H, R1 B. 센서: n3, n2 압력·온도·내부 에너지.
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [3e4 1e4 0.5 0; 20 420 0.25 0];
        model.input_units = {'Pa', ''};
        p = struct('area_port', 3e-4, 'p0', 2e5, 'x0', 0.6, 'L1', 3, 'L2', 2, 'Dh', 0.0195, 'p_init', 2e5, 'x_init', 0.5, ...
            'R_th', 0.002, 'p_out', 2e5, 'x_out', 0.3);
        model.p = p;
        TR = 'Thermal/Thermal Elements/Thermal Reference';
        S = 'Two-Phase Fluid/Sources/';
        pipe = @(len, extra) [{'length', num(len), 'length_unit', 'm', 'Dh', num(p.Dh), 'Dh_unit', 'm', 'p_init', num(p.p_init), 'p_init_unit', 'Pa', 'x_init', num(p.x_init)}, area('area', p.area_port), chamber_energy('quality'), extra];
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Quality'), {'reservoir_quality', num(p.x0)}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            with_input(item([S 'Pressure Source (2P)'], [{'pressure_differential_unit', 'Pa', 'power_spec', 'foundation.enum.power_spec.none'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'}), 1, {'L2'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {}, {'n1', 'n2'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Pipe (2P)'], pipe(p.L1, {}), {'n2', 'h1', 'n3'}, {'L1', 'L2', 'R1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 's'}, {'L1', 'R1'})
            with_input(item([TS 'Controlled Temperature Source'], {}, {'s', 'g'}, {'L1', 'R2'}), 2, {'R1'})
            item(TR, {}, {'g'}, {'L1'})
            item([E 'Pipe (2P)'], pipe(p.L2, {'inertia', 'true', 'mdot_init', '0', 'mdot_init_unit', 'kg/s'}), {'n3', 'n4'}, {'L1', 'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p_out), reservoir_energy('Quality'), {'reservoir_quality', num(p.x_out)}, area('area_A', p.area_port)], {'n4'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n3'}, {'L1'}), [3 4 5], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n2'}, {'L1'}), [6 7 8], {'R1', 'R2', 'R3'})
            };
        model.output_names = {'mdot', 'phi', 'p3', 'T3', 'u3', 'p2', 'T2', 'u2'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'J/kg', 'Pa', 'K', 'J/kg'};
    case 'TP7'
        % 059h 기계 변환기 둘. 저장조 n0 (지정 2e5 Pa, 건도 0.5) → 압력 원천 (입력 u1 Δp, 일률 없음) → n1 → 유량 센서 → n5
        % → 유동 저항 → n2 = 병진 변환기 (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량 400 K) → 유동 저항 → n3 = 회전 변환기
        % (음 방향, 각도 입력 u2 = sin(πt/2) − 1, 지정 환경 압력 1.5e5 Pa, 열 포트 비움, 관성-감쇠기 축) → 유동 저항 → n6
        % → 저장조 (지정 1e5 Pa, 건도 0.5). 배출구가 있어 유동 저항의 흐름이 한 방향이다 (막다른 절점에서 흐름이 뒤집히면
        % 절점 u가 수 ms 안에 바뀌어 출력이 압력 오차에 매우 민감해진다).
        % 포트: 병진 L1 A, L2 C, L3 H, R1 R. 회전 (각도 입력) L1 A, L2 q, L3 R, R1 H, R2 C. 센서: n2, n3.
        model.t_end = 4;
        model.timeout = 7200;
        model.inputs = [5e4 0 0.5 0.3; 1 -1 0.25 0];
        model.input_units = {'Pa', ''};
        p = struct('area_port', 1e-4, 'p0', 2e5, 'x0', 0.5, 'dp_r', 2e4, 'mdot_r', 2e-3, ...
            'S', 1e-3, 'V1', 2e-4, 'xd0', 0.01, 'p10', 2e5, 'x10', 0.5, 'm', 1, 'k', 2e4, 'c', 20, ...
            'R_th', 2, 'm_th', 0.2, 'c_th', 500, 'Tm0', 400, ...
            'D', 2e-5, 'V2', 5e-5, 'p_env', 1.5e5, 'p20', 2e5, 'x20', 0.4, 'J', 1e-3, 'cr', 0.02, 'p_vent', 1e5, 'x_vent', 0.5);
        model.p = p;
        ME = 'Mechanical/';
        S = 'Two-Phase Fluid/Sources/';
        high_mech = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
        resistance = [{'delta_p_nominal', num(p.dp_r), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_r), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)];
        translational = [{'length_init', num(p.xd0), 'length_init_unit', 'm', 'dead_volume', num(p.V1), 'dead_volume_unit', 'm^3', ...
            'p_init', num(p.p10), 'p_init_unit', 'Pa', 'x_init', num(p.x10)}, chamber_energy('quality'), area('interface_area', p.S), area('area_A', p.area_port)];
        rotational = [{'mech_orientation', 'foundation.enum.MechOrientationRotational.Negative', ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'volume_displacement', num(p.D), 'volume_displacement_unit', 'm^3/rad', ...
            'dead_volume', num(p.V2), 'dead_volume_unit', 'm^3', 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'environment_pressure', num(p.p_env), 'environment_pressure_unit', 'Pa', 'p_init', num(p.p20), 'p_init_unit', 'Pa', 'x_init', num(p.x20)}, ...
            chamber_energy('quality'), area('area_A', p.area_port)];
        model.blocks = {
            item([U 'Two-Phase Fluid Properties (2P)'], properties_params(), {'n0'}, {'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p0), reservoir_energy('Quality'), {'reservoir_quality', num(p.x0)}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            with_input(item([S 'Pressure Source (2P)'], [{'pressure_differential_unit', 'Pa', 'power_spec', 'foundation.enum.power_spec.none'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'}), 1, {'L2'})
            with_outputs(item([N 'Flow Rate Sensor (2P)'], {}, {'n1', 'n5'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Flow Resistance (2P)'], resistance, {'n5', 'n2'}, {'L1', 'R1'})
            item([E 'Translational Mechanical Converter (2P)'], translational, {'n2', 'gt', 'h1', 'm1'}, {'L1', 'L2', 'L3', 'R1'})
            item([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high_mech('v', 0, 'm/s')], {'m1'}, {'L1'})
            item([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high_mech('x', 0, 'm')], {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gt'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high_thermal('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Flow Resistance (2P)'], resistance, {'n2', 'n3'}, {'L1', 'R1'})
            with_input(item([E 'Rotational Mechanical Converter (2P)'], rotational, {'n3', 'sh', 'gr'}, {'L1', 'L3', 'R2'}), 2, {'L2'})
            item([E 'Flow Resistance (2P)'], resistance, {'n3', 'n6'}, {'L1', 'R1'})
            item([E 'Reservoir (2P)'], [specified_pressure(p.p_vent), reservoir_energy('Quality'), {'reservoir_quality', num(p.x_vent)}, area('area_A', p.area_port)], {'n6'}, {'L1'})
            item([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high_mech('w', 0, 'rad/s')], {'sh'}, {'L1'})
            item([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.cr)}, {'sh', 'gr'}, {'L1', 'R1'})
            item([ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, {'L1'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n2'}, {'L1'}), [3 4 5], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], {'temperature', 'true', 'internal_energy', 'true'}, {'n3'}, {'L1'}), [6 7 8], {'R1', 'R2', 'R3'})
            };
        model.output_names = {'mdot', 'phi', 'p2', 'T2', 'u2', 'p3', 'T3', 'u3'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'J/kg', 'Pa', 'K', 'J/kg'};
    otherwise
        error('unknown two-phase model %s', name);
end
end

function params = properties_params()
% Two-Phase Fluid Properties (2P) 블록의 매개변수: 물 표 (CSV)와 스칼라 (u_min 0, u_max 3.6 MJ/kg,
% p_crit 22.064 MPa, p_atm 101325 Pa, q_rev 0.01 Pa). 표의 압력 격자가 임계압력 아래이므로 임계 영역 자름은 쓰지 않는다.
data = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'two_phase_water_tables.csv'));
liquid = data(data(:, 1) == 1, :);
vapor = data(data(:, 1) == 2, :);
liquid_rows = max(liquid(:, 2));
vapor_rows = max(vapor(:, 2));
columns = max(liquid(:, 3));
table = @(rows, count, k) mat2str(reshape(rows(:, k), count, columns), 17);
first_column = liquid(liquid(:, 2) == 1, :);
params = {'u_min', '0', 'u_min_unit', 'J/kg', 'u_max', '3600000', 'u_max_unit', 'J/kg', ...
    'p_TLU', mat2str(first_column(:, 5)', 17), 'p_TLU_unit', 'Pa', ...
    'p_crit', '22064000', 'p_crit_unit', 'Pa', 'p_atm', '101325', 'p_atm_unit', 'Pa', 'q_rev', '0.01', 'q_rev_unit', 'Pa', ...
    'unorm_liq', mat2str(liquid(1:liquid_rows, 4), 17), 'unorm_vap', mat2str(vapor(1:vapor_rows, 4), 17), ...
    'v_liq', table(liquid, liquid_rows, 6), 'v_liq_unit', 'm^3/kg', 'v_vap', table(vapor, vapor_rows, 6), 'v_vap_unit', 'm^3/kg', ...
    's_liq', table(liquid, liquid_rows, 7), 's_liq_unit', 'J/(kg*K)', 's_vap', table(vapor, vapor_rows, 7), 's_vap_unit', 'J/(kg*K)', ...
    'T_liq', table(liquid, liquid_rows, 8), 'T_liq_unit', 'K', 'T_vap', table(vapor, vapor_rows, 8), 'T_vap_unit', 'K', ...
    'nu_liq', table(liquid, liquid_rows, 9), 'nu_liq_unit', 'm^2/s', 'nu_vap', table(vapor, vapor_rows, 9), 'nu_vap_unit', 'm^2/s', ...
    'k_liq', table(liquid, liquid_rows, 10), 'k_liq_unit', 'W/(m*K)', 'k_vap', table(vapor, vapor_rows, 10), 'k_vap_unit', 'W/(m*K)', ...
    'Pr_liq', table(liquid, liquid_rows, 11), 'Pr_vap', table(vapor, vapor_rows, 11), ...
    'u_sat_liq', mat2str(first_column(:, 12)', 17), 'u_sat_liq_unit', 'J/kg', ...
    'u_sat_vap', mat2str(first_column(:, 13)', 17), 'u_sat_vap_unit', 'J/kg'};
end

function [blocks, names, units] = property_sensor_blocks(node, offset, suffix)
% 절점 node에 붙이는 059g2 물성 센서 묶음 (출력 23개, 번호는 offset 다음부터).
% Simscape 포트: A = L1. 포화 센서는 오른쪽 R (T_l, T_v, p_l, p_v), 위쪽 L2, L3 (u 또는 h), 아래쪽 R 뒤쪽 (v 또는 ρ).
% 열역학 센서 R (T, h, ρ, v, s), 수송 센서 R (μ, ν, k, Pr), 건도 센서 R1. 켠 포트만 차례로 붙는다.
N = 'Two-Phase Fluid/Sensors/';
o = offset;
saturation_a = {'temperature_measure', 'true', 'pressure_measure', 'true', ...
    'energy_measure', 'foundation.enum.EnergyMeasurement.SaturatedEnthalpy', ...
    'density_measure', 'foundation.enum.DensityMeasurement.SaturatedDensity'};
saturation_b = {'temperature_measure', 'false', 'pressure_measure', 'false', ...
    'energy_measure', 'foundation.enum.EnergyMeasurement.SaturatedInternalEnergy', ...
    'density_measure', 'foundation.enum.DensityMeasurement.SaturatedSpecificVolume'};
thermodynamic = {'temperature', 'true', 'enthalpy', 'true', 'density', 'true', 'specific_volume', 'true', 'entropy', 'true'};
transport = {'dynamic_viscosity_measure', 'true', 'kinematic_viscosity_measure', 'true', ...
    'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'};
blocks = {
    with_outputs(item([N 'Saturation Properties Sensor (2P)'], saturation_a, {node}, {'L1'}), o + (1:8), {'R1', 'R2', 'R3', 'R4', 'L2', 'L3', 'R5', 'R6'})
    with_outputs(item([N 'Saturation Properties Sensor (2P)'], saturation_b, {node}, {'L1'}), o + (9:12), {'L2', 'L3', 'R1', 'R2'})
    with_outputs(item([N 'Thermodynamic Properties Sensor (2P)'], thermodynamic, {node}, {'L1'}), o + (13:17), {'R1', 'R2', 'R3', 'R4', 'R5'})
    with_outputs(item([N 'Transport Properties Sensor (2P)'], transport, {node}, {'L1'}), o + (18:21), {'R1', 'R2', 'R3', 'R4'})
    with_outputs(item([N 'Vapor Quality Sensor (2P)'], {}, {node}, {'L1'}), o + 22, {'R1'})
    with_outputs(item([N 'Vapor Quality Sensor (2P)'], {'vapor_fraction_spec', 'foundation.enum.vapor_fraction_spec.void_fraction'}, {node}, {'L1'}), o + 23, {'R1'})
    };
base = {'Tsl', 'Tsv', 'psl', 'psv', 'hsl', 'hsv', 'rhosl', 'rhosv', 'usl', 'usv', 'vsl', 'vsv', ...
    'T', 'h', 'rho', 'v', 's', 'mu', 'nu', 'k', 'Pr', 'x', 'alpha'};
names = strcat(base, suffix);
units = {'K', 'K', 'Pa', 'Pa', 'J/kg', 'J/kg', 'kg/m^3', 'kg/m^3', 'J/kg', 'J/kg', 'm^3/kg', 'm^3/kg', ...
    'K', 'J/kg', 'kg/m^3', 'm^3/kg', 'J/(kg*K)', 'Pa*s', 'm^2/s', 'W/(m*K)', '1', '1', '1'};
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
