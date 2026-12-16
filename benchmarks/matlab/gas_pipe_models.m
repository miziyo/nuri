function model = gas_pipe_models(name)
% 작업 059d: 기체 관과 기계 변환기 시험 모델 GP1, GC1의 매개변수와 Simscape 블록 목록.
% 블록 항목의 꼴은 gas_basic_models.m과 같다 (lib, params, ports, handles, input, outputs).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 물성: 기본 공기 (Gas Properties 블록 없음). 모든 매개변수를 SI 단위로 적는다.
% 핸들: 관 A = L1, H = L2, B = R1. 병진 변환기 A = L1, C = L2, H = L3, (입력 R1), R = R1 또는 R2.
% 회전 변환기 A = L1, 입력 q = L2, R = L3, H = R1, C = R2. 기계 기준 절점 gt, gr은 Nuri에서 ground다.

E = 'Gas/Elements/';
N = 'Gas/Sensors/';
H = 'Thermal/Thermal Elements/';
ME = 'Mechanical/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
area = @(name, value) {name, num(value), [name '_unit'], 'm^2'};
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-13';
switch name
    case 'GP1'
        % 입력 압력 저장조 n0 (u1, 320 K) → 관 1 (L 5, S 1e-3, D_h 0.0357, 벽 h1 → 열 저항 → 열 질량) → n1
        % → 관 2 (L 0.5, S 1e-4, D_h 0.0113, 관성, 단열) → n2 → Mach 센서 (면적 1e-4) → n4 → 유량 센서 → 대기 저장조 n3.
        % 입구 압력이 0.6e5 ~ 6e5 Pa로 바뀌어 흐름이 뒤집히고, 큰 압력에서 관 2 출구가 막힌다.
        model.t_end = 2;
        model.inputs = [2.7e5 3.3e5 1 0];
        p = struct('T_in', 320, 'L1', 5, 'S1', 1e-3, 'D1', 0.0357, 'La1', 0.1, 'e1', 15e-6, 'p10', 2e5, 'T10', 300, ...
            'L2', 0.5, 'S2', 1e-4, 'D2', 0.0113, 'La2', 0.2, 'e2', 3e-5, 'p20', 1.5e5, 'T20', 300, ...
            'R_th', 0.05, 'm_th', 2, 'c_th', 500, 'Tm0', 300);
        model.p = p;
        pipe = @(L, S, D, La, e, p0, T0, inertia) [{'length', num(L), 'length_unit', 'm', 'area', num(S), 'area_unit', 'm^2', ...
            'Dh', num(D), 'Dh_unit', 'm', 'length_add', num(La), 'length_add_unit', 'm', 'roughness', num(e), 'roughness_unit', 'm', ...
            'inertia', inertia, 'p_init', num(p0), 'p_init_unit', 'Pa', 'T_init', num(T0), 'T_init_unit', 'K'}];
        model.blocks = {
            with_input(item([E 'Reservoir (G)'], [{'pressure_input', 'true', 'reservoir_temperature', num(p.T_in), 'reservoir_temperature_unit', 'K'}, area('area_A', p.S1)], {'n0'}, {'L1'}), 1, {'R1'})
            item([E 'Pipe (G)'], pipe(p.L1, p.S1, p.D1, p.La1, p.e1, p.p10, p.T10, 'false'), {'n0', 'h1', 'n1'}, {'L1', 'L2', 'R1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Pipe (G)'], [pipe(p.L2, p.S2, p.D2, p.La2, p.e2, p.p20, p.T20, 'true'), {'mdot_init', '0', 'mdot_init_unit', 'kg/s'}], {'n1', 'h2', 'n2'}, {'L1', 'L2', 'R1'})
            with_outputs(item([N 'Mach Number Sensor (G)'], area('area', p.S2), {'n2', 'n4'}, {'L1', 'R1'}), 7, {'R2'})
            with_outputs(item([N 'Flow Rate Sensor (G)'], {}, {'n4', 'n3'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Reservoir (G)'], area('area_A', p.S2), {'n3'}, {'L1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n1'}, {'L1'}), [3 4], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [5 6], {'R1', 'R2'})
            };
        model.output_names = {'mdot', 'phi', 'p1', 'T1', 'p2', 'T2', 'mach2'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'Pa', 'K', '1'};
    case 'GC1'
        % 입력 압력 저장조 n0 (u1, 330 K) → 고정 국부 조임 (5e-6 m²) → n1 = 병진 변환기 A (S 1e-3, V_dead 2e-5, x0 0.01, 대기 환경).
        % 병진 R = 질량 m1 (스프링, 감쇠기로 기준), C = 기준. 벽 h1 → 열 저항 → 열 질량.
        % n1 → 고정 국부 조임 (2e-6 m²) → n2 = 회전 변환기 A (D 2e-5 m³/rad, V_dead 5e-5, 음 방향, 각도 입력 u2,
        % 지정 환경 압력 1.5e5 Pa, 단열). 회전 R = 축 sh (관성, 감쇠기), C = 기준.
        model.t_end = 2;
        model.inputs = [2e5 3e5 2 0; 0.2 -0.3 1 0];
        p = struct('T_in', 330, 'S_port', 1e-4, 'S_r1', 5e-6, 'S_r2', 2e-6, ...
            'S', 1e-3, 'V1', 2e-5, 'S_A1', 1e-4, 'x0', 0.01, 'p10', 2e5, 'T10', 300, 'm', 1, 'k', 2e4, 'c', 20, ...
            'R_th', 2, 'm_th', 0.2, 'c_th', 500, 'Tm0', 300, ...
            'D', 2e-5, 'V2', 5e-5, 'S_A2', 1e-4, 'p_env', 1.5e5, 'p20', 2e5, 'T20', 310, 'J', 1e-3, 'cr', 0.02);
        model.p = p;
        restriction = @(value) [{'restriction_type', 'foundation.enum.restriction_type.fixed'}, area('restriction_area', value), area('area', p.S_port)];
        translational = [{'length_init', num(p.x0), 'length_init_unit', 'm', 'dead_volume', num(p.V1), 'dead_volume_unit', 'm^3'}, ...
            area('interface_area', p.S), area('area_A', p.S_A1), high('p_I', p.p10, 'Pa'), high('T_I', p.T10, 'K')];
        rotational = [{'mech_orientation', 'foundation.enum.MechOrientationRotational.Negative', ...
            'rotation_spec', 'foundation.enum.RotationSpec.InputSignal', 'volume_displacement', num(p.D), 'volume_displacement_unit', 'm^3/rad', ...
            'dead_volume', num(p.V2), 'dead_volume_unit', 'm^3', 'environment_spec', 'foundation.enum.pressure_spec.specified', ...
            'environment_pressure', num(p.p_env), 'environment_pressure_unit', 'Pa'}, area('area_A', p.S_A2), high('p_I', p.p20, 'Pa'), high('T_I', p.T20, 'K')];
        model.blocks = {
            with_input(item([E 'Reservoir (G)'], [{'pressure_input', 'true', 'reservoir_temperature', num(p.T_in), 'reservoir_temperature_unit', 'K'}, area('area_A', p.S_port)], {'n0'}, {'L1'}), 1, {'R1'})
            item([E 'Local Restriction (G)'], restriction(p.S_r1), {'n0', 'n1'}, {'L1', 'R1'})
            item([E 'Translational Mechanical Converter (G)'], translational, {'n1', 'gt', 'h1', 'm1'}, {'L1', 'L2', 'L3', 'R1'})
            item([ME 'Translational Elements/Mass'], [{'mass', num(p.m)}, high('v', 0, 'm/s')], {'m1'}, {'L1'})
            item([ME 'Translational Elements/Translational Spring'], [{'spr_rate', num(p.k)}, high('x', 0, 'm')], {'m1', 'gt'}, {'L1', 'R1'})
            item([ME 'Translational Elements/Translational Damper'], {'D', num(p.c)}, {'m1', 'gt'}, {'L1', 'R1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h1', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Local Restriction (G)'], restriction(p.S_r2), {'n1', 'n2'}, {'L1', 'R1'})
            with_input(item([E 'Rotational Mechanical Converter (G)'], rotational, {'n2', 'sh', 'h2', 'gr'}, {'L1', 'L3', 'R1', 'R2'}), 2, {'L2'})
            item([ME 'Rotational Elements/Inertia'], [{'inertia', num(p.J)}, high('w', 0, 'rad/s')], {'sh'}, {'L1'})
            item([ME 'Rotational Elements/Rotational Damper'], {'D', num(p.cr)}, {'sh', 'gr'}, {'L1', 'R1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n1'}, {'L1'}), [1 2], {'R1', 'R2'})
            with_outputs(item([ME 'Mechanical Sensors/Ideal Translational Motion Sensor'], {}, {'m1', 'gt'}, {'L1', 'R1'}), [3 4], {'R2', 'R3'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [5 6], {'R1', 'R2'})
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
