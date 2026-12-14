function model = il_converters_models(name)
% 작업 058c: 등온 액체 기계 변환기 시험 모델 C1, C2, C3의 매개변수와 Simscape 블록 목록.
% 블록 항목: lib (fl_lib 아래 경로), params, ports (보존 포트 순서대로 절점 이름), input (입력 신호 번호 또는 0),
%   outputs (센서 출력 번호 목록). handles를 주면 포트 핸들 [LConn RConn]에서 보존 포트의 번호이고,
%   input_handle은 입력 신호 포트의 번호다. 주지 않으면 두 포트 블록은 [LConn(1) RConn(1)], 한 포트 블록은 첫 핸들이며
%   나머지 핸들이 순서대로 입력, 출력이다.
% 기계 기준 절점: gt (병진 기준), gr (회전 기준), gp (위치 기반 병진 세계). Nuri에서는 모두 ground다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b.

IL = 'Isothermal Liquid/';
ME = 'Mechanical/';
TP = 'Translational/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
block = @(lib, params, ports, input, outputs) struct('lib', lib, 'params', {params}, 'ports', {ports}, 'input', input, 'outputs', outputs, 'handles', [], 'input_handle', 0);
model.name = name;
model.n_out = 201;
model.t_end = 1;
switch name
    case 'C1'
        % 기본 물성. 대기 저장조 n0 → 압력 원천 → n1 → 질량 유량 센서 → n2 → 고정 국부 조임 → n3 = 병진 변환기 A.
        % 변환기 R = 질량 m1 (스프링, 감쇠기로 기준에 연결), C = 기준. 압축성, 상태 변위 x0 = 0.01 m, 대기 환경 압력.
        model.fluid = struct();
        model.p = struct('area', 2e-6, 'S', 1e-3, 'V0', 2e-5, 'x0', 0.01, 'p0', 101325, 'm', 1, 'k', 2e4, 'c', 20);
        p = model.p;
        model.inputs = [2.5e5 3e5 2 0];
        converter = block([IL 'Elements/Translational Mechanical Converter (IL)'], {'interface_area', num(p.S), 'dead_volume', num(p.V0), ...
            'x0', num(p.x0), 'x0_unit', 'm', 'p0', num(p.p0), 'p0_unit', 'Pa'}, {'n3', 'm1', 'gt'}, 0, []);
        converter.handles = [1 3 2];
        model.blocks = {
            block([IL 'Elements/Reservoir (IL)'], {}, {'n0'}, 0, [])
            block([IL 'Sources/Pressure Source (IL)'], {}, {'n0', 'n1'}, 1, [])
            block([IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n1', 'n2'}, 0, 1)
            block([IL 'Elements/Local Restriction (IL)'], {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(p.area), 'Cd', '0.64', 'Re_c', '150'}, {'n2', 'n3'}, 0, [])
            converter
            block([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high('v', 0, 'm/s')], {'m1'}, 0, [])
            block([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high('x', 0, 'm')], {'m1', 'gt'}, 0, [])
            block([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, 0, [])
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'n3'}, 0, 2)
            block([ME 'Mechanical Sensors/Ideal Translational Motion Sensor'], {'reference', 'foundation.enum.MeasurementReference.absolute'}, {'m1'}, 0, [3 4])
            block([ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gt'}, 0, [])
            };
        model.output_names = {'mdot', 'p3', 'v', 'x'};
    case 'C2'
        % 물성 블록 (058a I2와 같음). 저장조 n0 (2e5 Pa) → 압력 원천 → n1 → 원형 층류 누설 → n2 = 회전 변환기 a의 A.
        % a: 압축성, 입력 각도 (u2), 음 방향, 지정 환경 압력 1.5e5 Pa. b: 압축성 없음, 상태 각도 θ0 = 0.3 rad, 양 방향, 대기 환경 압력.
        % b의 A = n3 (체적실, 층류 누설로 n0에 연결). 두 변환기의 R = 축 sh (관성, 감쇠기), C = 기준.
        model.fluid = struct('rho_L_atm', 850, 'beta_L_atm', 1.5e9, 'beta_gain', 6, 'nu_atm', 4e-5, ...
            'air_fraction', 0.01, 'polytropic_index', 1.4, 'rho_g_atm', 1.225, 'p_crit', 2e6, 'p_atm', 101325, 'p_min', 1, 'linear', true, 'dissolution', true);
        f = model.fluid;
        model.p = struct('p_res', 2e5, 'd', 1e-3, 'L', 0.5, ...
            'Da', 2e-5, 'Va', 5e-5, 'p_env_a', 1.5e5, 'pa0', 2e5, ...
            'Db', 1e-5, 'Vb', 1e-5, 'theta_b', 0.3, 'p_nom_b', 2e5, ...
            'V3', 1e-4, 'p30', 2e5, 'J', 1e-3, 'c', 0.02);
        p = model.p;
        model.inputs = [2e5 1e5 1 0; 0.3 -0.6 0.5 0];
        properties = {'rho_L_atm', num(f.rho_L_atm), 'bulk_modulus_model', 'foundation.enum.bulk_modulus_model.linear', ...
            'beta_L_atm', num(f.beta_L_atm), 'beta_L_atm_unit', 'Pa', 'beta_gain', num(f.beta_gain), 'nu_atm', num(f.nu_atm), ...
            'air_fraction', num(f.air_fraction), 'polytropic_index', num(f.polytropic_index), 'rho_g_atm', num(f.rho_g_atm), ...
            'air_dissolution_model', 'true', 'p_crit', num(f.p_crit), 'p_crit_unit', 'Pa', 'p_atm', num(f.p_atm), 'p_atm_unit', 'Pa'};
        converter_a = block([IL 'Elements/Rotational Mechanical Converter (IL)'], {'mech_orientation', 'foundation.enum.MechOrientationRotational.Negative', ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'volume_displacement', num(p.Da), 'dead_volume', num(p.Va), ...
            'pressure_spec', 'foundation.enum.pressure_spec.specified', 'environment_pressure', num(p.p_env_a), 'environment_pressure_unit', 'Pa', ...
            'p0', num(p.pa0), 'p0_unit', 'Pa'}, {'n2', 'sh', 'gr'}, 2, []);
        converter_a.handles = [1 3 4];
        converter_a.input_handle = 2;
        converter_b = block([IL 'Elements/Rotational Mechanical Converter (IL)'], {'theta0', num(p.theta_b), 'theta0_unit', 'rad', ...
            'volume_displacement', num(p.Db), 'dead_volume', num(p.Vb), 'dynamic_compressibility', 'false', ...
            'p_nominal', num(p.p_nom_b), 'p_nominal_unit', 'Pa'}, {'n3', 'sh', 'gr'}, 0, []);
        converter_b.handles = [1 2 3];
        leakage = {'diameter', num(p.d), 'length', num(p.L)};
        model.blocks = {
            block('Isothermal Liquid/Utilities/Isothermal Liquid Properties (IL)', properties, {'n0'}, 0, [])
            block([IL 'Elements/Reservoir (IL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_res), 'reservoir_pressure_unit', 'Pa'}, {'n0'}, 0, [])
            block([IL 'Sources/Pressure Source (IL)'], {}, {'n0', 'n1'}, 1, [])
            block([IL 'Elements/Laminar Leakage (IL)'], leakage, {'n1', 'n2'}, 0, [])
            converter_a
            converter_b
            block([IL 'Elements/Constant Volume Chamber (IL)'], [{'volume', num(p.V3)}, high('p_I', p.p30, 'Pa')], {'n3'}, 0, [])
            block([IL 'Elements/Laminar Leakage (IL)'], leakage, {'n3', 'n0'}, 0, [])
            block([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high('w', 0, 'rad/s')], {'sh'}, 0, [])
            block([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.c)}, {'sh', 'gr'}, 0, [])
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'n2'}, 0, 1)
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'n3'}, 0, 2)
            block([ME 'Mechanical Sensors/Ideal Rotational Motion Sensor'], {'reference', 'foundation.enum.MeasurementReference.absolute'}, {'sh'}, 0, [3 4])
            block([ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, 0, [])
            };
        model.output_names = {'p2', 'p3', 'w', 'angle'};
    case 'C3'
        % 기본 물성. 대기 저장조 n0 → 압력 원천 → n1 → 고정 국부 조임 → n2 = IL-PB 변환기 a의 Af (B = 세계, F = 질량 t1). 압축성.
        % 질량 t1: 스프링 (PB, 시작 길이 0.02 m), 감쇠기 (PB). IL-PB 변환기 b: 압축성 없음, B = t1, F = 세계, Af = n3,
        % 지정 환경 압력 3e5 Pa. n3 = 체적실, 층류 누설로 n0에 연결.
        model.fluid = struct();
        model.p = struct('area', 1e-6, 'Sa', 5e-4, 'Va', 1e-5, 'pa0', 101325, 'k', 1e4, 'rest', 0.05, 'L0', 0.02, 'm', 0.5, 'c', 10, ...
            'Sb', 2e-4, 'Vb', 1e-5, 'p_env_b', 3e5, 'p_nom_b', 3e5, 'V3', 5e-5, 'p30', 3e5, 'd', 5e-4, 'L', 0.2);
        p = model.p;
        model.inputs = [1.5e5 2e5 3 0];
        converter_a = block([IL 'Elements/Translational Mechanical Converter (IL-PB)'], {'interface_area', num(p.Sa), 'dead_volume', num(p.Va), ...
            'p_init', num(p.pa0), 'p_init_unit', 'Pa'}, {'gp', 't1', 'n2'}, 0, []);
        converter_a.handles = [1 3 2];
        converter_b = block([IL 'Elements/Translational Mechanical Converter (IL-PB)'], {'interface_area', num(p.Sb), 'dead_volume', num(p.Vb), ...
            'pressure_spec', 'foundation.enum.pressure_spec.specified', 'environment_pressure', num(p.p_env_b), 'environment_pressure_unit', 'Pa', ...
            'dynamic_compressibility', 'false', 'p_nominal', num(p.p_nom_b), 'p_nominal_unit', 'Pa'}, {'t1', 'gp', 'n3'}, 0, []);
        converter_b.handles = [1 3 2];
        model.blocks = {
            block([IL 'Elements/Reservoir (IL)'], {}, {'n0'}, 0, [])
            block([IL 'Sources/Pressure Source (IL)'], {}, {'n0', 'n1'}, 1, [])
            block([IL 'Elements/Local Restriction (IL)'], {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(p.area), 'Cd', '0.64', 'Re_c', '150'}, {'n1', 'n2'}, 0, [])
            converter_a
            block([TP 'Elements/Translational Spring (PB)'], [{'stiffness', num(p.k)}, high('rest_length', p.rest, 'm'), high('length', p.L0, 'm')], {'gp', 't1'}, 0, [])
            block([TP 'Elements/Mass (PB)'], [{'mass', num(p.m)}, high('v', 0, 'm/s')], {'t1'}, 0, [])
            block([TP 'Elements/Translational Damper (PB)'], {'damping', num(p.c)}, {'gp', 't1'}, 0, [])
            converter_b
            block([IL 'Elements/Constant Volume Chamber (IL)'], [{'volume', num(p.V3)}, high('p_I', p.p30, 'Pa')], {'n3'}, 0, [])
            block([IL 'Elements/Laminar Leakage (IL)'], {'diameter', num(p.d), 'length', num(p.L)}, {'n3', 'n0'}, 0, [])
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'n2'}, 0, 1)
            block([IL 'Sensors/Pressure Sensor (IL)'], {'pressure_measure', 'foundation.enum.pressure_measure.absolute'}, {'n3'}, 0, 2)
            block([TP 'Sensors/Translational Motion Sensor (PB)'], {'reference', 'foundation.enum.MeasurementReference.absolute'}, {'t1'}, 0, [3 4])
            block([TP 'Elements/Translational World (PB)'], {}, {'gp'}, 0, [])
            };
        model.output_names = {'p2', 'p3', 'v', 'x'};
    otherwise
        error('unknown model %s', name);
end
end
