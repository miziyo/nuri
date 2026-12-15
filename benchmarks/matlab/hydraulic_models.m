function model = hydraulic_models(name)
% 작업 058d, 058f: 유압 (Hydraulic) 시험 모델 H1~H5의 매개변수와 Simscape 블록 목록 (H4, H5는 유압-기계 변환기).
% 블록 항목 형식은 il_converters_models.m과 같다 (lib는 fl_lib 아래 경로, handles와 input_handle은 선택).
% 유압 기준 절점 gh는 Nuri에서 ground다. 압력은 계기 압력 [Pa]다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b.

H = 'Hydraulic/';
IL = 'Isothermal Liquid/';
ME = 'Mechanical/';
num = @(value) num2str(value, 17);
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
block = @(lib, params, ports, input, outputs) struct('lib', lib, 'params', {params}, 'ports', {ports}, 'input', input, 'outputs', outputs, 'handles', [], 'input_handle', 0);
% 포트 핸들 (R2026a): 원천은 [P, 입력, T] 또는 상수 원천 [P, T], 입력 체적실은 [입력, A], 가변 조임은 [입력, A, B],
% 유량 센서는 [A, Q, B, M]이다.
source = @(lib, params, ports, input) setfield(setfield(block(lib, params, ports, input, []), 'handles', [3 1]), 'input_handle', 2);
constant_source = @(lib, params, ports) setfield(block(lib, params, ports, 0, []), 'handles', [2 1]);
input_chamber = @(lib, params, ports, input) setfield(setfield(block(lib, params, ports, input, []), 'handles', 2), 'input_handle', 1);
fluid_block = @(fluid) block([H 'Hydraulic Utilities/Custom Hydraulic Fluid'], {'density', num(fluid.density), ...
    'viscosity_kin', num(fluid.viscosity_kin), 'bulk', num(fluid.bulk), 'alpha', num(fluid.alpha), 'suppress_warning', 'true'}, {'n1'}, 0, []);
flow_sensor = @(ports, outputs) setfield(block([H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'], {}, ports, 0, outputs), 'handles', [1 3]);
% 유압-기계 변환기의 포트 핸들은 [C, A, R (또는 S), 입력]이다. 보존 포트 순서 (A, R, C)는 핸들 [2 3 1]이다.
converter = @(kind, params, ports) setfield(block([H 'Hydraulic Elements/' kind ' Hydro-Mechanical Converter'], params, ports, 0, []), 'handles', [2 3 1]);
on = 'simscape.enum.onoff.on';
model.name = name;
model.n_out = 201;
model.t_end = 1;
switch name
    case 'H1'
        % 사용자 유체 (ρ 870, ν 3e-5, β 1.2e9, α 0.01). 압력 원천 (gh → n0) → 유량 센서 → n1 → 고정 조임 (압력 비) →
        % 체적실 n2 (1e-4 m³) → 가변 조임 (Reynolds) → 피스톤 체적실 n3 → 선형 저항 → gh.
        model.fluid = struct('density', 870, 'viscosity_kin', 3e-5, 'bulk', 1.2e9, 'alpha', 0.01);
        model.p = struct('area', 2e-6, 'V2', 1e-4, 'min_area', 1e-12, 'S', 5e-4, 'x0', 0.05, 'V_dead', 1e-5, 'R', 2e10, 'k_sh', 1.4);
        p = model.p;
        model.inputs = [3e6 5e6 2 0; 8e-7 1e-6 1 0; 0.02 0 1.5 0];
        variable_orifice = block([H 'Hydraulic Elements/Variable Area Hydraulic Orifice'], {'C_d', '0.7', 'min_area', num(p.min_area), ...
            'lam_spec', '2', 'Re_cr', '12'}, {'n2', 'n3'}, 2, []);
        variable_orifice.handles = [2 3];
        variable_orifice.input_handle = 1;
        model.blocks = {
            fluid_block(model.fluid)
            source([H 'Hydraulic Sources/Hydraulic Pressure Source'], {}, {'gh', 'n0'}, 1)
            flow_sensor({'n0', 'n1'}, [1 2])
            block([H 'Hydraulic Elements/Constant Area Hydraulic Orifice'], {'area', num(p.area), 'C_d', '0.7', 'lam_spec', '1', 'B_lam', '0.999'}, {'n1', 'n2'}, 0, [])
            block([H 'Hydraulic Elements/Constant Volume Hydraulic Chamber'], [{'ch_volume', num(p.V2), 'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa')], {'n2'}, 0, [])
            variable_orifice
            input_chamber([H 'Hydraulic Elements/Hydraulic Piston Chamber'], [{'area', num(p.S), 'init_pos', num(p.x0), 'or', '1', 'V_dead', num(p.V_dead), ...
                'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa')], {'n3'}, 3)
            block([H 'Hydraulic Elements/Linear Hydraulic Resistance'], {'resistance', num(p.R)}, {'n3', 'gh'}, 0, [])
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n2', 'gh'}, 0, 3)
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n3', 'gh'}, 0, 4)
            block([H 'Hydraulic Elements/Hydraulic Reference'], {}, {'gh'}, 0, [])
            };
        model.output_names = {'q', 'mdot', 'p2', 'p3'};
    case 'H2'
        % 사용자 유체 (ρ 880, ν 1.5e-5, β 1e9, α 0.008). 유량 원천 (gh → n1) → 탄성 벽 원통 체적실 n1 → 유체 관성 → n2 → 유량 센서 → 저항 관 → 가변 체적실 n3 →
        % 고정 조임 (Reynolds) → gh.
        model.fluid = struct('density', 880, 'viscosity_kin', 1.5e-5, 'bulk', 1e9, 'alpha', 0.008);
        model.p = struct('d1', 0.02, 'L1', 0.5, 'K', 2e-11, 'tau', 0.02, 'A_in', 1e-4, 'L_in', 2, 'q0', 2e-4, ...
            'd_tube', 0.008, 'L_tube', 3, 'L_add', 0.5, 'eps', 2e-5, 'V_dead', 5e-5, 'area', 2e-5, 'k_sh', 1.4);
        p = model.p;
        model.inputs = [3e-4 2e-4 1 0; 1e-4 2e-4 2 0];
        model.blocks = {
            fluid_block(model.fluid)
            source([H 'Hydraulic Sources/Hydraulic Flow Rate Source'], {}, {'gh', 'n1'}, 1)
            block([H 'Hydraulic Elements/Constant Volume Hydraulic Chamber'], [{'ch_sp', 'foundation.enum.chamberGeometry.length_diameter', ...
                'wall_type', 'foundation.enum.chamber_spec.flexible', 'd_in', num(p.d1), 'length', num(p.L1), 'pr_r_coef', num(p.K), ...
                'time_const', num(p.tau), 'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa'), high('diameter_incr', 0, 'm')], {'n1'}, 0, [])
            block([H 'Hydraulic Elements/Fluid Inertia'], [{'area', num(p.A_in), 'length', num(p.L_in)}, high('q', p.q0, 'm^3/s')], {'n1', 'n2'}, 0, [])
            flow_sensor({'n2', 'n4'}, [1 2])
            block([H 'Hydraulic Elements/Hydraulic Resistive Tube'], {'d_in', num(p.d_tube), 'length', num(p.L_tube), 'length_ad', num(p.L_add), ...
                'roughness', num(p.eps)}, {'n4', 'n3'}, 0, [])
            input_chamber([H 'Hydraulic Elements/Variable Hydraulic Chamber'], [{'V_dead', num(p.V_dead), 'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa')], {'n3'}, 2)
            block([H 'Hydraulic Elements/Constant Area Hydraulic Orifice'], {'area', num(p.area), 'C_d', '0.7', 'lam_spec', '2', 'Re_cr', '12'}, {'n3', 'gh'}, 0, [])
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n1', 'gh'}, 0, 3)
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n3', 'gh'}, 0, 4)
            block([H 'Hydraulic Elements/Hydraulic Reference'], {}, {'gh'}, 0, [])
            };
        model.output_names = {'q', 'mdot', 'p1', 'p3'};
    case 'H3'
        % 사용자 유체 (ρ 900, ν 2e-5, β 1.4e9, α 0.002). 상수 압력 원천 (gh → n1, 2e6 Pa) → 선형 저항 →
        % 강체 벽 원통 체적실 n2 (지름 0.02 m, 길이 0.3 m, 막음, 상수 질량 유량 원천 gh → n2) →
        % 질량 유량 원천 (n2 → n3) → n3 (상수 유량 원천 gh → n3, n1과 무한 저항) → H-IL 연결 → IL 체적실 m1 → IL 층류 누설 → IL 저장조.
        model.fluid = struct('density', 900, 'viscosity_kin', 2e-5, 'bulk', 1.4e9, 'alpha', 0.002);
        model.p = struct('p_s', 2e6, 'R', 1e10, 'd2', 0.02, 'L2', 0.3, 'mdot_c', 5e-3, 'q_c', 1e-5, 'V_IL', 2e-4, 'p_IL0', 3e5, 'd', 1e-3, 'L', 0.5, 'k_sh', 1.4);
        p = model.p;
        model.inputs = [2e-3 0 1 0];
        model.blocks = {
            fluid_block(model.fluid)
            constant_source([H 'Hydraulic Sources/Hydraulic Constant Pressure Source'], {'commanded_pressure', num(p.p_s), 'commanded_pressure_unit', 'Pa'}, {'gh', 'n1'})
            block([H 'Hydraulic Elements/Linear Hydraulic Resistance'], {'resistance', num(p.R)}, {'n1', 'n2'}, 0, [])
            block([H 'Hydraulic Elements/Constant Volume Hydraulic Chamber'], [{'ch_sp', 'foundation.enum.chamberGeometry.length_diameter', ...
                'd_in', num(p.d2), 'length', num(p.L2), 'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa')], {'n2'}, 0, [])
            block([H 'Hydraulic Elements/Hydraulic Cap'], {}, {'n2'}, 0, [])
            constant_source([H 'Hydraulic Sources/Hydraulic Constant Mass Flow Rate Source'], {'commanded_mass_flow', num(p.mdot_c), 'commanded_mass_flow_unit', 'kg/s'}, {'gh', 'n2'})
            source([H 'Hydraulic Sources/Hydraulic Mass Flow Rate Source'], {}, {'n2', 'n3'}, 1)
            constant_source([H 'Hydraulic Sources/Hydraulic Constant Flow Rate Source'], {'commanded_flow_rate', num(p.q_c), 'commanded_flow_rate_unit', 'm^3/s'}, {'gh', 'n3'})
            block([H 'Hydraulic Elements/Infinite Hydraulic Resistance'], {}, {'n1', 'n3'}, 0, [])
            block([H 'Hydraulic Utilities/Interface (H-IL)'], {}, {'n3', 'm1'}, 0, [])
            block([IL 'Elements/Constant Volume Chamber (IL)'], [{'volume', num(p.V_IL)}, high('p_I', p.p_IL0, 'Pa')], {'m1'}, 0, [])
            block([IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(p.d), 'length', num(p.L)}, {'m1', 'm0'}, 0, [])
            block([IL 'Elements/Reservoir (IL)'], {}, {'m0'}, 0, [])
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n2', 'gh'}, 0, 1)
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n3', 'gh'}, 0, 2)
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'m1'}, 0, 3)
            block([H 'Hydraulic Elements/Hydraulic Reference'], {}, {'gh'}, 0, [])
            };
        model.output_names = {'p2', 'p3', 'p_IL'};
    case 'H4'
        % 사용자 유체 (ρ 860, ν 2.5e-5, β 1.3e9, α 0.006). 압력 원천 (gh → n0) → 유량 센서 → n1 → 고정 조임 (Reynolds) → n2 =
        % 병진 변환기 a의 A (압축성, 위치 계산, x0 0.01 m, 양 방향). 변환기 b (압축성 없음, 음 방향)의 A = 체적실 n3,
        % n3 → 선형 저항 → n4 (상수 압력 원천 1e6 Pa). 두 변환기의 R = 질량 m1 (스프링, 감쇠기로 기준에), C = 기준 gt.
        model.fluid = struct('density', 860, 'viscosity_kin', 2.5e-5, 'bulk', 1.3e9, 'alpha', 0.006);
        model.p = struct('area', 1e-5, 'S_a', 1e-3, 'V_dead_a', 2e-5, 'x0', 0.01, 'S_b', 4e-4, 'V3', 1e-4, 'R', 2e9, 'p_s', 1e6, ...
            'm', 2, 'k', 5e4, 'c', 400, 'k_sh', 1.4);
        p = model.p;
        model.inputs = [1.5e6 2e6 2 0];
        model.blocks = {
            fluid_block(model.fluid)
            source([H 'Hydraulic Sources/Hydraulic Pressure Source'], {}, {'gh', 'n0'}, 1)
            flow_sensor({'n0', 'n1'}, [1 2])
            block([H 'Hydraulic Elements/Constant Area Hydraulic Orifice'], {'area', num(p.area), 'C_d', '0.7', 'lam_spec', '2', 'Re_cr', '12'}, {'n1', 'n2'}, 0, [])
            converter('Translational', {'area', num(p.S_a), 'or', '1', 'compressibility', on, 'init_pos', num(p.x0), 'init_pos_unit', 'm', ...
                'V_dead', num(p.V_dead_a), 'V_dead_unit', 'm^3', 'k_sh', num(p.k_sh), 'initial_pressure', '0', 'initial_pressure_unit', 'Pa'}, {'n2', 'm1', 'gt'})
            converter('Translational', {'area', num(p.S_b), 'or', '2'}, {'n3', 'm1', 'gt'})
            block([H 'Hydraulic Elements/Constant Volume Hydraulic Chamber'], [{'ch_volume', num(p.V3), 'k_sh', num(p.k_sh)}, high('pressure', 0, 'Pa')], {'n3'}, 0, [])
            block([H 'Hydraulic Elements/Linear Hydraulic Resistance'], {'resistance', num(p.R)}, {'n3', 'n4'}, 0, [])
            constant_source([H 'Hydraulic Sources/Hydraulic Constant Pressure Source'], {'commanded_pressure', num(p.p_s), 'commanded_pressure_unit', 'Pa'}, {'gh', 'n4'})
            block([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high('v', 0, 'm/s')], {'m1'}, 0, [])
            block([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high('x', 0, 'm')], {'m1', 'gt'}, 0, [])
            block([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, 0, [])
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n2', 'gh'}, 0, 3)
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n3', 'gh'}, 0, 4)
            block([ME 'Mechanical Sensors/Ideal Translational Motion Sensor'], {'reference', 'foundation.enum.MeasurementReference.absolute'}, {'m1'}, 0, [5 6])
            block([ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gt'}, 0, [])
            block([H 'Hydraulic Elements/Hydraulic Reference'], {}, {'gh'}, 0, [])
            };
        model.output_names = {'q', 'mdot', 'p2', 'p3', 'v', 'x'};
    case 'H5'
        % 사용자 유체 (ρ 875, ν 2e-5, β 1.1e9, α 0.004). 압력 원천 (gh → n0) → 유량 센서 → n1 → 고정 조임 (압력 비) → n2 =
        % 회전 변환기 a의 A (압축성, 각도 계산, θ0 2 rad, 음 방향, 시작 압력 1e5 Pa). 변환기 b (압축성, 입력 각도 u2, 양 방향,
        % 시작 압력 2e6 Pa)의 A = n3, n3 → 선형 저항 → n4 (상수 압력 원천 2e6 Pa). 변환기 c (압축성 없음, 양 방향)의 A = n4.
        % 세 변환기의 S = 축 sh (관성, 스프링, 감쇠기로 기준에), C = 기준 gr.
        model.fluid = struct('density', 875, 'viscosity_kin', 2e-5, 'bulk', 1.1e9, 'alpha', 0.004);
        model.p = struct('area', 1e-5, 'D_a', 2e-5, 'V_dead_a', 5e-5, 'theta0', 2, 'p0_a', 1e5, 'D_b', 1e-5, 'V_dead_b', 2e-5, 'p0_b', 2e6, ...
            'R', 2e9, 'p_s', 2e6, 'D_c', 5e-6, 'J', 2e-3, 'k', 50, 'c', 0.5, 'k_sh', 1.4);
        p = model.p;
        model.inputs = [1e6 2e6 1 0; 0.3 0.5 0.5 0];
        converter_b = converter('Rotational', {'D', num(p.D_b), 'or', '1', 'compressibility', on, ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'V_dead', num(p.V_dead_b), 'V_dead_unit', 'm^3', ...
            'k_sh', num(p.k_sh), 'initial_pressure', num(p.p0_b), 'initial_pressure_unit', 'Pa'}, {'n3', 'sh', 'gr'});
        converter_b.input = 2;
        converter_b.input_handle = 4;
        model.blocks = {
            fluid_block(model.fluid)
            source([H 'Hydraulic Sources/Hydraulic Pressure Source'], {}, {'gh', 'n0'}, 1)
            flow_sensor({'n0', 'n1'}, [1 2])
            block([H 'Hydraulic Elements/Constant Area Hydraulic Orifice'], {'area', num(p.area), 'C_d', '0.7', 'lam_spec', '1', 'B_lam', '0.999'}, {'n1', 'n2'}, 0, [])
            converter('Rotational', {'D', num(p.D_a), 'or', '2', 'compressibility', on, 'initial_angle', num(p.theta0), 'initial_angle_unit', 'rad', ...
                'V_dead', num(p.V_dead_a), 'V_dead_unit', 'm^3', 'k_sh', num(p.k_sh), 'initial_pressure', num(p.p0_a), 'initial_pressure_unit', 'Pa'}, {'n2', 'sh', 'gr'})
            converter_b
            block([H 'Hydraulic Elements/Linear Hydraulic Resistance'], {'resistance', num(p.R)}, {'n3', 'n4'}, 0, [])
            constant_source([H 'Hydraulic Sources/Hydraulic Constant Pressure Source'], {'commanded_pressure', num(p.p_s), 'commanded_pressure_unit', 'Pa'}, {'gh', 'n4'})
            converter('Rotational', {'D', num(p.D_c), 'or', '1'}, {'n4', 'sh', 'gr'})
            block([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high('w', 0, 'rad/s')], {'sh'}, 0, [])
            block([ME 'Rotational Elements/Rotational Spring'], [{'spr_rate', num(p.k)}, high('phi', 0, 'rad')], {'sh', 'gr'}, 0, [])
            block([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.c)}, {'sh', 'gr'}, 0, [])
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n2', 'gh'}, 0, 3)
            block([H 'Hydraulic Sensors/Hydraulic Pressure Sensor'], {}, {'n3', 'gh'}, 0, 4)
            block([ME 'Mechanical Sensors/Ideal Rotational Motion Sensor'], {'reference', 'foundation.enum.MeasurementReference.absolute'}, {'sh'}, 0, [5 6])
            block([ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, 0, [])
            block([H 'Hydraulic Elements/Hydraulic Reference'], {}, {'gh'}, 0, [])
            };
        model.output_names = {'q', 'mdot', 'p2', 'p3', 'w', 'angle'};
    otherwise
        error('unknown model %s', name);
end
end
