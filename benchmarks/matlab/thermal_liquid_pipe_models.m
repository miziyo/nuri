function model = thermal_liquid_pipe_models(name)
% 작업 059b: 열액체 관과 기계 변환기 시험 모델 P1, C1의 매개변수와 Simscape 블록 목록.
% 블록 항목 형식은 thermal_liquid_basic_models.m과 같다: lib (fl_lib 아래 경로), params, ports (보존 포트의 절점 이름),
%   handles (보존 포트 핸들 이름: 'L1'은 LConn(1), 'R2'는 RConn(2)), input (입력 신호 번호), input_handle, outputs, output_handles.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b.
% 물성: 기본 물 표 (benchmarks/data/thermal_liquid_water_iapws.csv, 공기 0.5 %, 용해 없음). Nuri는 같은 표가 기본값이다.
% 기계 기준 절점: gt (병진), gr (회전). Nuri에서는 모두 ground다.

E = 'Thermal Liquid/Elements/';
N = 'Thermal Liquid/Sensors/';
U = 'Thermal Liquid/Utilities/';
H = 'Thermal/Thermal Elements/';
ME = 'Mechanical/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-10';
model.fluid = water_fluid();
switch name
    case 'P1'
        % 저장조 n0 (3e5 Pa, 340 K) → 관 1 (L 10, S 1e-4, D_h 0.0113, 압축성, 벽 h1은 열 질량)
        % → n1 → 관 2 (L 0.1, S 2e-4, D_h 0.016, 관성, 벽 h2는 단열) → n2 → 유량 센서 → 입력 압력 저장조 n3 (300 K).
        % 관 1의 전도 길이는 5√(4S/π) (L/2보다 짧음), 관 2는 L/2다. 흐름이 뒤집혀 층류, 이음, 난류, NTU 상한을 모두 지난다.
        model.t_end = 2;
        model.inputs = [2.5e5 3e5 1 0];
        p = struct('p_in', 3e5, 'T_in', 340, 'T_out', 300, ...
            'L1', 10, 'S1', 1e-4, 'D1', 0.0113, 'La1', 0.5, 'e1', 5e-5, 'p10', 2e5, 'T10', 320, ...
            'L2', 0.1, 'S2', 2e-4, 'D2', 0.016, 'La2', 2, 'e2', 15e-6, 'p20', 2e5, 'T20', 310, ...
            'm_th', 0.5, 'c_th', 500, 'Tm0', 300);
        model.p = p;
        pipe = @(L, S, D, La, e, p0, T0, inertia) {'length', num(L), 'length_unit', 'm', 'area', num(S), 'area_unit', 'm^2', ...
            'Dh', num(D), 'Dh_unit', 'm', 'length_add', num(La), 'length_add_unit', 'm', 'roughness', num(e), 'roughness_unit', 'm', ...
            'inertia', inertia, 'p0', num(p0), 'p0_unit', 'Pa', 'T0', num(T0), 'T0_unit', 'K'};
        model.blocks = {
            item([U 'Thermal Liquid Settings (TL)'], settings_params(model.fluid), {'n0'}, {'R1'})
            item([E 'Reservoir (TL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p_in), 'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(p.T_in), 'area', num(p.S1)}, {'n0'}, {'L1'})
            item([E 'Pipe (TL)'], pipe(p.L1, p.S1, p.D1, p.La1, p.e1, p.p10, p.T10, 'false'), {'n0', 'h1', 'n1'}, {'L1', 'L2', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'h1'}, {'L1'})
            item([E 'Pipe (TL)'], [pipe(p.L2, p.S2, p.D2, p.La2, p.e2, p.p20, p.T20, 'true'), {'mdot0', '0', 'mdot0_unit', 'kg/s'}], {'n1', 'h2', 'n2'}, {'L1', 'L2', 'R1'})
            with_outputs(item([N 'Flow Rate Sensor (TL)'], {'energy_flow_measure', 'true'}, {'n2', 'n3'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            with_input(item([E 'Reservoir (TL)'], {'pressure_input', 'true', 'reservoir_temperature', num(p.T_out), 'area', num(p.S2)}, {'n3'}, {'L1'}), 1, {'R1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n1'}, {'L1'}), [3 4], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [5 6], {'R1', 'R2'})
            };
        model.output_names = {'mdot', 'phi', 'p1', 'T1', 'p2', 'T2'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'Pa', 'K'};
    case 'C1'
        % 입력 압력 저장조 n0 (330 K) → 고정 국부 조임 (5e-6 m²) → n1 = 병진 변환기 A (S 1e-3, V_dead 2e-5, x0 0.01, 대기 환경).
        % 병진 R = 질량 m1 (스프링, 감쇠기로 기준), C = 기준. 벽 h1 → 열 저항 → 열 질량.
        % n1 → 고정 국부 조임 (2e-6 m²) → n2 = 회전 변환기 A (D 2e-5 m³/rad, V_dead 5e-5, 음 방향, 각도 입력 u2,
        % 지정 환경 압력 1.5e5 Pa, 단열). 회전 R = 축 sh (관성, 감쇠기), C = 기준.
        model.t_end = 2;
        model.inputs = [2e5 3e5 2 0; 0.2 -0.3 1 0];
        p = struct('T_in', 330, 'S_port', 1e-4, 'S_r1', 5e-6, 'S_r2', 2e-6, 'Cd', 0.7, ...
            'S', 1e-3, 'V1', 2e-5, 'x0', 0.01, 'p10', 2e5, 'T10', 300, 'm', 1, 'k', 2e4, 'c', 20, ...
            'R_th', 2, 'm_th', 0.2, 'c_th', 500, 'Tm0', 300, ...
            'D', 2e-5, 'V2', 5e-5, 'p_env', 1.5e5, 'p20', 2e5, 'T20', 310, 'J', 1e-3, 'cr', 0.02);
        model.p = p;
        restriction = @(area) {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(area), 'area', num(p.S_port), 'Cd', num(p.Cd)};
        translational = {'interface_area', num(p.S), 'dead_volume', num(p.V1), 'x0', num(p.x0), 'x0_unit', 'm', ...
            'p0', num(p.p10), 'p0_unit', 'Pa', 'T0', num(p.T10), 'T0_unit', 'K'};
        rotational = {'mech_orientation', 'foundation.enum.MechOrientationRotational.Negative', ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'volume_displacement', num(p.D), 'dead_volume', num(p.V2), ...
            'area', num(p.S_port), 'environment_spec', 'foundation.enum.pressure_spec.specified', ...
            'environment_pressure', num(p.p_env), 'environment_pressure_unit', 'Pa', 'p0', num(p.p20), 'p0_unit', 'Pa', 'T0', num(p.T20), 'T0_unit', 'K'};
        model.blocks = {
            item([U 'Thermal Liquid Settings (TL)'], settings_params(model.fluid), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (TL)'], {'pressure_input', 'true', 'reservoir_temperature', num(p.T_in), 'area', num(p.S_port)}, {'n0'}, {'L1'}), 1, {'R1'})
            item([E 'Local Restriction (TL)'], restriction(p.S_r1), {'n0', 'n1'}, {'L1', 'R1'})
            item([E 'Translational Mechanical Converter (TL)'], translational, {'n1', 'gt', 'h1', 'm1'}, {'L1', 'L2', 'L3', 'R1'})
            item([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high('v', 0, 'm/s')], {'m1'}, {'L1'})
            item([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high('x', 0, 'm')], {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, {'L1', 'R1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Local Restriction (TL)'], restriction(p.S_r2), {'n1', 'n2'}, {'L1', 'R1'})
            with_input(item([E 'Rotational Mechanical Converter (TL)'], rotational, {'n2', 'sh', 'h2', 'gr'}, {'L1', 'L3', 'R1', 'R2'}), 2, {'L2'})
            item([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high('w', 0, 'rad/s')], {'sh'}, {'L1'})
            item([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.cr)}, {'sh', 'gr'}, {'L1', 'R1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n1'}, {'L1'}), [1 2], {'R1', 'R2'})
            with_outputs(item([ME 'Mechanical Sensors/Ideal Translational Motion Sensor'], {}, {'m1', 'gt'}, {'L1', 'R1'}), [3 4], {'R2', 'R3'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [5 6], {'R1', 'R2'})
            with_outputs(item([ME 'Mechanical Sensors/Ideal Rotational Motion Sensor'], {}, {'sh', 'gr'}, {'L1', 'R1'}), [7 8], {'R2', 'R3'})
            item([ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gt'}, {'L1'})
            item([ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, {'L1'})
            };
        model.output_names = {'p1', 'T1', 'v', 'x', 'p2', 'T2', 'w', 'angle'};
        model.output_units = {'Pa', 'K', 'm/s', 'm', 'Pa', 'K', 'rad/s', 'rad'};
    otherwise
        error('unknown model %s', name);
end
end

function entry = item(lib, params, ports, handles)
entry = struct('lib', lib, 'params', {params}, 'ports', {ports}, 'handles', {handles}, ...
    'input', 0, 'input_handle', '', 'outputs', [], 'output_handles', {{}});
end

function entry = with_input(entry, indices, handles)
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

function fluid = water_fluid()
% 기본 물 물성표 (Nuri water_thermal_liquid()와 같은 IAPWS 값). 행: 온도 11개, 열: 압력 12개.
data = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'thermal_liquid_water_iapws.csv'));
fluid.T = unique(data(:, 1))';
fluid.p = unique(data(:, 2))';
shape = @(column) reshape(data(:, column), numel(fluid.p), numel(fluid.T))';
fluid.rho = shape(3);
fluid.beta = shape(4);
fluid.alpha = shape(5);
fluid.u = shape(6);
fluid.cp = shape(7);
fluid.nu = shape(8);
fluid.k = shape(9);
fluid.T_atm = 293.15;
fluid.p_atm = 101325;
fluid.air_fraction = 0.005;
fluid.R_air = 287;
fluid.dissolution = false;
fluid.p_crit = 3e6;
end

function params = settings_params(f)
m = @(value) mat2str(value, 17);
params = {'T_TLU', m(f.T), 'T_TLU_unit', 'K', 'p_TLU', m(f.p), 'p_TLU_unit', 'Pa', ...
    'T_min', m(f.T(1)), 'T_min_unit', 'K', 'T_max', m(f.T(end)), 'T_max_unit', 'K', ...
    'p_min', m(f.p(1)), 'p_min_unit', 'Pa', 'p_max', m(f.p(end)), 'p_max_unit', 'Pa', ...
    'T_atm', m(f.T_atm), 'T_atm_unit', 'K', 'p_atm', m(f.p_atm), 'p_atm_unit', 'Pa', ...
    'rho_TLU', m(f.rho), 'rho_TLU_unit', 'kg/m^3', 'beta_TLU', m(f.beta), 'beta_TLU_unit', 'Pa', ...
    'alpha_TLU', m(f.alpha), 'alpha_TLU_unit', '1/K', 'u_TLU', m(f.u), 'u_TLU_unit', 'J/kg', ...
    'cp_TLU', m(f.cp), 'cp_TLU_unit', 'J/(kg*K)', 'nu_TLU', m(f.nu), 'nu_TLU_unit', 'm^2/s', ...
    'k_TLU', m(f.k), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', m(f.air_fraction), ...
    'R_air', m(f.R_air), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', mat2str(f.dissolution), ...
    'p_crit', m(f.p_crit), 'p_crit_unit', 'Pa'};
end
