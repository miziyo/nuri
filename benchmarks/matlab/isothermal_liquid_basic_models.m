function model = isothermal_liquid_basic_models(name)
% 작업 058a: 등온 액체 기본 망 시험 모델 I1, I2의 매개변수와 Simscape 블록 목록.
% 절점 이름은 n으로 시작한다. 첫 블록의 첫 포트 절점에 Solver Configuration을 잇는다.
% 블록 항목: lib (fl_lib/Isothermal Liquid 아래 경로), params (이름, 값 쌍),
%   ports (보존 포트 순서대로 절점 이름, 포트 번호는 블록의 LConn·RConn 중 보존 포트 순서),
%   input (입력 신호 번호 또는 0), outputs (센서 출력 번호 목록, 신호 포트 순서).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 체적실의 시작 압력은 High 목표로 둔다.

E = 'Elements/';
S = 'Sources/';
N = 'Sensors/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
model.name = name;
model.n_out = 201;
switch name
    case 'I1'
        % 기본 물성 (공기 0.5 %, 상수 탄성 계수). 대기 저장조 n0 → 제어 압력 원천 → n1 → 유량 센서 → n2
        % → 고정 국부 조임 → 체적실 n3 → (유동 저항, 원형 층류 누설, 무한 저항) → n0. n3에 막음과 절대 압력 센서.
        model.t_end = 2;
        model.p = struct('area', 1e-5, 'Cd', 0.64, 'Re_c', 150, 'V', 1e-3, 'p0', 101325, ...
            'dp_nom', 1e5, 'mdot_nom', 0.05, 'lam', 1e-3, 'd', 1e-3, 'L', 5);
        p = model.p;
        model.fluid = struct();
        model.inputs = [5e5 6e5 1 0];
        model.blocks = {
            struct('lib', [E 'Reservoir (IL)'], 'params', {{}}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [S 'Pressure Source (IL)'], 'params', {{}}, 'ports', {{'n0', 'n1'}}, 'input', 1, 'outputs', [])
            struct('lib', [N 'Flow Rate Sensor (IL)'], 'params', {{'sensor_type', 'foundation.enum.mass_volumetric_sensor.mass_volumetric'}}, 'ports', {{'n1', 'n2'}}, 'input', 0, 'outputs', [1 2])
            struct('lib', [E 'Local Restriction (IL)'], 'params', {{'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(p.area), 'Cd', num(p.Cd), 'Re_c', num(p.Re_c)}}, 'ports', {{'n2', 'n3'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Constant Volume Chamber (IL)'], 'params', {[{'volume', num(p.V)}, high('p_I', p.p0, 'Pa')]}, 'ports', {{'n3'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Flow Resistance (IL)'], 'params', {{'delta_p_nominal', num(p.dp_nom), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_nom), 'laminar_fraction', num(p.lam)}}, 'ports', {{'n3', 'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Laminar Leakage (IL)'], 'params', {{'diameter', num(p.d), 'length', num(p.L)}}, 'ports', {{'n3', 'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Infinite Flow Resistance (IL)'], 'params', {{}}, 'ports', {{'n3', 'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Cap (IL)'], 'params', {{}}, 'ports', {{'n3'}}, 'input', 0, 'outputs', [])
            struct('lib', [N 'Pressure Sensor (IL)'], 'params', {{'pressure_measure', 'foundation.enum.pressure_measure.absolute'}}, 'ports', {{'n3'}}, 'input', 0, 'outputs', 3)
            };
        model.output_names = {'mdot', 'qdot', 'p3'};
    case 'I2'
        % 물성 블록: ρ_L 850, β_L 1.5e9, 선형 탄성 계수 K 6, ν 4e-5, 공기 1 %, n 1.4, 용해 p_c 2e6.
        % 저장조 n0 (2e5 Pa 지정) → 제어 부피 유량 원천 → n1 → 부피 유량 센서 → 체적실 n2.
        % n2 → 가변 국부 조임 (포트 면적 1e-5, 압력 회복) → 입력 압력 저장조 n3.
        % n2 → 고리 층류 누설 → n0, n2 → 저항 지정 층류 누설 → n3, n3 → 상수 질량 유량 원천 → n2.
        % 센서: n2 게이지 압력, n2 − n3 압력 차.
        model.t_end = 3;
        model.fluid = struct('rho_L_atm', 850, 'beta_L_atm', 1.5e9, 'beta_gain', 6, 'nu_atm', 4e-5, ...
            'air_fraction', 0.01, 'polytropic_index', 1.4, 'rho_g_atm', 1.225, 'p_crit', 2e6, 'p_atm', 101325, 'p_min', 1, 'linear', true, 'dissolution', true);
        f = model.fluid;
        model.p = struct('p_res', 2e5, 'V', 2e-4, 'p0', 3e5, 'min_area', 1e-6, 'max_area', 3e-6, 'port_area', 1e-5, ...
            'Cd', 0.7, 'Re_c', 100, 'd_in', 1e-3, 'd_out', 1.2e-3, 'L', 0.1, 'R', 5e9, 'mdot', 2e-3);
        p = model.p;
        model.inputs = [2e-5 0 0.5 0; 1.5e-6 2e-6 1 0; 5e4 1.5e5 0.5 0];
        properties = {'rho_L_atm', num(f.rho_L_atm), 'bulk_modulus_model', 'foundation.enum.bulk_modulus_model.linear', ...
            'beta_L_atm', num(f.beta_L_atm), 'beta_L_atm_unit', 'Pa', 'beta_gain', num(f.beta_gain), 'nu_atm', num(f.nu_atm), ...
            'air_fraction', num(f.air_fraction), 'polytropic_index', num(f.polytropic_index), 'rho_g_atm', num(f.rho_g_atm), ...
            'air_dissolution_model', 'true', 'p_crit', num(f.p_crit), 'p_crit_unit', 'Pa', 'p_atm', num(f.p_atm), 'p_atm_unit', 'Pa'};
        model.blocks = {
            struct('lib', 'Utilities/Isothermal Liquid Properties (IL)', 'params', {properties}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Reservoir (IL)'], 'params', {{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_res), 'reservoir_pressure_unit', 'Pa'}}, 'ports', {{'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [S 'Flow Rate Source (IL)'], 'params', {{'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric'}}, 'ports', {{'n0', 'n1'}}, 'input', 1, 'outputs', [])
            struct('lib', [N 'Flow Rate Sensor (IL)'], 'params', {{'sensor_type', 'foundation.enum.mass_volumetric_sensor.volumetric'}}, 'ports', {{'n1', 'n2'}}, 'input', 0, 'outputs', 1)
            struct('lib', [E 'Constant Volume Chamber (IL)'], 'params', {[{'volume', num(p.V)}, high('p_I', p.p0, 'Pa')]}, 'ports', {{'n2'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Local Restriction (IL)'], 'params', {{'min_area', num(p.min_area), 'max_area', num(p.max_area), 'area', num(p.port_area), 'Cd', num(p.Cd), 'Re_c', num(p.Re_c), 'pressure_recovery', 'true'}}, 'ports', {{'n2', 'n3'}}, 'input', 2, 'outputs', [])
            struct('lib', [E 'Reservoir (IL)'], 'params', {{'pressure_input', 'true'}}, 'ports', {{'n3'}}, 'input', 3, 'outputs', [])
            struct('lib', [E 'Laminar Leakage (IL)'], 'params', {{'cross_section_geometry', 'foundation.enum.cross_section_geometry.annular', 'inner_diameter', num(p.d_in), 'outer_diameter', num(p.d_out), 'length', num(p.L)}}, 'ports', {{'n2', 'n0'}}, 'input', 0, 'outputs', [])
            struct('lib', [E 'Laminar Leakage (IL)'], 'params', {{'cross_section_geometry', 'foundation.enum.cross_section_geometry.custom', 'resistance', num(p.R), 'resistance_unit', 'Pa/(m^3/s)'}}, 'ports', {{'n2', 'n3'}}, 'input', 0, 'outputs', [])
            struct('lib', [S 'Flow Rate Source (IL)'], 'params', {{'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num(p.mdot)}}, 'ports', {{'n3', 'n2'}}, 'input', 0, 'outputs', [])
            struct('lib', [N 'Pressure Sensor (IL)'], 'params', {{'pressure_measure', 'foundation.enum.pressure_measure.gauge'}}, 'ports', {{'n2'}}, 'input', 0, 'outputs', 2)
            struct('lib', [N 'Pressure Sensor (IL)'], 'params', {{}}, 'ports', {{'n2', 'n3'}}, 'input', 0, 'outputs', 3)
            };
        model.output_names = {'qdot', 'p2_gauge', 'dp23'};
    otherwise
        error('unknown model %s', name);
end
end
