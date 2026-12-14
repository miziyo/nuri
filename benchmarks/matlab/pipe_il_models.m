function model = pipe_il_models(name)
% 작업 058b: Pipe (IL)와 Liquid Properties Sensor (IL) 시험 모델 P1, P2의 매개변수와 Simscape 블록 목록.
% 블록 항목 형식은 isothermal_liquid_basic_models.m과 같다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b.

E = 'Elements/';
S = 'Sources/';
N = 'Sensors/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
model.name = name;
model.n_out = 201;
switch name
    case 'P1'
        % 기본 물성. 저장조 n0 (5e5 Pa 지정) → 제어 압력 원천 → n1 → 질량 유량 센서 → n2
        % → 압축성 관 1 (관성 없음) → n3 → 압축성 없는 관 2 → n4 = 저장조 (5e5 Pa 지정).
        % n3에 물성 센서 (출력 5개 모두). 유량 방향이 바뀌고 층류, 이음, 난류 구간을 모두 지난다.
        model.t_end = 2;
        model.p = struct('p_res', 5e5, ...
            'L1', 10, 'S1', 1e-4, 'D1', 0.0113, 'La1', 1, 'e1', 15e-6, 'p01', 5e5, ...
            'L2', 5, 'S2', 2e-4, 'D2', 0.016, 'La2', 0.5, 'e2', 5e-5);
        p = model.p;
        model.fluid = struct();
        model.inputs = [3e5 0 1 0];
        reservoir = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_res), 'reservoir_pressure_unit', 'Pa'};
        model.blocks = {
            struct('lib', [E 'Reservoir (IL)'], 'params', {reservoir}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [S 'Pressure Source (IL)'], 'params', {{}}, 'ports', {{'n0', 'n1'}}, 'input', 1, 'outputs', [])
            struct('lib', [N 'Flow Rate Sensor (IL)'], 'params', {{}}, 'ports', {{'n1', 'n2'}}, 'input', 0, 'outputs', 1)
            struct('lib', [E 'Pipe (IL)'], 'params', {{'length', num(p.L1), 'area', num(p.S1), 'Dh', num(p.D1), 'length_add', num(p.La1), ...
                'roughness', num(p.e1), 'p0', num(p.p01), 'p0_unit', 'Pa'}}, 'ports', {{'n2', 'n3'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Pipe (IL)'], 'params', {{'length', num(p.L2), 'area', num(p.S2), 'Dh', num(p.D2), 'length_add', num(p.La2), ...
                'roughness', num(p.e2), 'dynamic_compressibility', 'false'}}, 'ports', {{'n3', 'n4'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Reservoir (IL)'], 'params', {reservoir}, 'ports', {{'n4'}}, 'input', 0, 'outputs', [])
            struct('lib', [N 'Liquid Properties Sensor (IL)'], 'params', {{'bulk_modulus_measure', 'true', 'entrained_air_measure', 'true', ...
                'dynamic_viscosity_measure', 'true', 'kinematic_viscosity_measure', 'true'}}, 'ports', {{'n3'}}, 'input', 0, 'outputs', [2 3 4 5 6])
            };
        model.output_names = {'mdot', 'rho3', 'beta3', 'theta3', 'mu3', 'nu3'};
    case 'P2'
        % 물성 블록: 058a I2와 같음 (선형 탄성 계수, 공기 1 %, 용해 p_c 2e6).
        % 저장조 n0 (2e5 Pa 지정) → 제어 압력 원천 → n1 → 관성 관 1 → n2 (체적실) → 질량 유량 센서 → n3
        % → 압축성 관 2 (관성 없음) → n4 = 입력 압력 저장조. n1에 물성 센서 (밀도, 탄성 계수, 공기 비), n2에 절대 압력 센서.
        % n1 압력은 5e4 ~ 5.5e5 Pa로 대기압 아래 (공기 팽창)와 위 (공기 용해)를 지난다.
        model.t_end = 2;
        model.fluid = struct('rho_L_atm', 850, 'beta_L_atm', 1.5e9, 'beta_gain', 6, 'nu_atm', 4e-5, ...
            'air_fraction', 0.01, 'polytropic_index', 1.4, 'rho_g_atm', 1.225, 'p_crit', 2e6, 'p_atm', 101325, 'p_min', 1, 'linear', true, 'dissolution', true);
        f = model.fluid;
        model.p = struct('p_res', 2e5, ...
            'L1', 20, 'S1', 5e-5, 'D1', 0.008, 'La1', 0, 'e1', 15e-6, 'p01', 2e5, 'm01', 1e-3, ...
            'V', 5e-4, 'pV', 2e5, ...
            'L2', 3, 'S2', 2e-5, 'D2', 0.005, 'La2', 0.2, 'e2', 15e-6, 'p02', 1.8e5);
        p = model.p;
        model.inputs = [2.5e5 1e5 2 0; 5e4 1.5e5 0.5 0];
        properties = {'rho_L_atm', num(f.rho_L_atm), 'bulk_modulus_model', 'foundation.enum.bulk_modulus_model.linear', ...
            'beta_L_atm', num(f.beta_L_atm), 'beta_L_atm_unit', 'Pa', 'beta_gain', num(f.beta_gain), 'nu_atm', num(f.nu_atm), ...
            'air_fraction', num(f.air_fraction), 'polytropic_index', num(f.polytropic_index), 'rho_g_atm', num(f.rho_g_atm), ...
            'air_dissolution_model', 'true', 'p_crit', num(f.p_crit), 'p_crit_unit', 'Pa', 'p_atm', num(f.p_atm), 'p_atm_unit', 'Pa'};
        model.blocks = {
            struct('lib', 'Utilities/Isothermal Liquid Properties (IL)', 'params', {properties}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Reservoir (IL)'], 'params', {{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_res), 'reservoir_pressure_unit', 'Pa'}}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [S 'Pressure Source (IL)'], 'params', {{}}, 'ports', {{'n0', 'n1'}}, 'input', 1, 'outputs', [])
            struct('lib', [E 'Pipe (IL)'], 'params', {{'length', num(p.L1), 'area', num(p.S1), 'Dh', num(p.D1), 'length_add', num(p.La1), ...
                'roughness', num(p.e1), 'inertia', 'true', 'p0', num(p.p01), 'p0_unit', 'Pa', 'mdot0', num(p.m01), 'mdot0_unit', 'kg/s'}}, 'ports', {{'n1', 'n2'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Constant Volume Chamber (IL)'], 'params', {[{'volume', num(p.V)}, high('p_I', p.pV, 'Pa')]}, 'ports', {{'n2'}}, 'input', 0, 'outputs', [])
            struct('lib', [N 'Flow Rate Sensor (IL)'], 'params', {{}}, 'ports', {{'n2', 'n3'}}, 'input', 0, 'outputs', 5)
            struct('lib', [E 'Pipe (IL)'], 'params', {{'length', num(p.L2), 'area', num(p.S2), 'Dh', num(p.D2), 'length_add', num(p.La2), ...
                'roughness', num(p.e2), 'p0', num(p.p02), 'p0_unit', 'Pa'}}, 'ports', {{'n3', 'n4'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Reservoir (IL)'], 'params', {{'pressure_input', 'true'}}, 'ports', {{'n4'}}, 'input', 2, 'outputs', [])
            struct('lib', [N 'Liquid Properties Sensor (IL)'], 'params', {{'bulk_modulus_measure', 'true', 'entrained_air_measure', 'true'}}, 'ports', {{'n1'}}, 'input', 0, 'outputs', [1 2 3])
            struct('lib', [N 'Pressure Sensor (IL)'], 'params', {{'pressure_measure', 'foundation.enum.pressure_measure.absolute'}}, 'ports', {{'n2'}}, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'rho1', 'beta1', 'theta1', 'p2', 'mdot'};
    otherwise
        error('unknown model %s', name);
end
end
