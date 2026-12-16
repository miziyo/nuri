function model = gas_basic_models(name)
% 작업 059c: 기체 기본 망 시험 모델의 매개변수와 Simscape 블록 목록.
% 블록 항목의 꼴은 thermal_liquid_basic_models.m과 같다 (lib, params, ports, handles, input, outputs).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 체적실과 열 질량의 시작값은 High 목표로 둔다. 모든 매개변수를 SI 단위로 적는다.

E = 'Gas/Elements/';
S = 'Gas/Sources/';
N = 'Gas/Sensors/';
U = 'Gas/Utilities/';
H = 'Thermal/Thermal Elements/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
area = @(name, value) {name, num(value), [name '_unit'], 'm^2'};
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-13';
switch name
    case 'G1'
        % 기본 공기 (Gas Properties 블록 없음).
        % 입력 저장조 n0 (압력 u1은 핸들 R2, 온도 u2는 R1) → Mach 센서 (면적 1e-5 m², 1에서 포화) → n1
        % → 가변 국부 조임 (면적 u3, 양쪽 방향으로 막힘) → 2포트 체적실 (A n2, B n3, 열 h) → 유동 저항 → n4
        % → 유량 센서 (질량, 부피, 에너지) → 대기 저장조 n5. h → 열 저항 → 열 질량 hm.
        % 센서: n2 절대 압력·온도, n0 게이지 압력, n2의 열역학 물성 4개와 수송 물성 4개.
        model.t_end = 4;
        model.inputs = [2.5e5 3e5 0.5 0; 40 300 0.25 0; 0.8e-5 1e-5 1 0];
        p = struct('area_port', 1e-3, 'S_max', 2e-5, 'S_mach', 1e-5, 'V', 5e-3, 'pc0', 2e5, 'Tc0', 300, ...
            'dp_nom', 1e5, 'mdot_nom', 0.01, 'R_th', 0.5, 'm_th', 0.5, 'c_th', 500, 'Tm0', 300);
        model.p = p;
        model.blocks = {
            with_input(item([E 'Reservoir (G)'], [{'pressure_input', 'true', 'temperature_input', 'true'}, area('area_A', p.area_port)], {'n0'}, {'L1'}), [1 2], {'R2', 'R1'})
            with_outputs(item([N 'Mach Number Sensor (G)'], area('area', p.S_mach), {'n0', 'n1'}, {'L1', 'R1'}), 1, {'R2'})
            with_input(item([E 'Local Restriction (G)'], [area('max_area', p.S_max), area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'}), 3, {'L2'})
            item([E 'Constant Volume Chamber (G)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'volume_unit', 'm^3'}, area('area_A', p.area_port), area('area_B', p.area_port), high('p_I', p.pc0, 'Pa'), high('T_I', p.Tc0, 'K')], {'n2', 'h', 'n3'}, {'L1', 'L2', 'R1'})
            item([E 'Flow Resistance (G)'], [{'delta_p_nominal', num(p.dp_nom), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_nom), 'mdot_nominal_unit', 'kg/s'}, area('area', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'})
            with_outputs(item([N 'Flow Rate Sensor (G)'], {'volumetric_flow_measure', 'true'}, {'n4', 'n5'}, {'L1', 'R1'}), [2 3 4], {'R2', 'R3', 'R4'})
            item([E 'Reservoir (G)'], area('area_A', p.area_port), {'n5'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [5 6], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'pressure_spec', 'foundation.enum.PressureMeasementSpec.Gauge'}, {'n0'}, {'L1'}), 7, {'R1'})
            with_outputs(item([N 'Thermodynamic Properties Sensor (G)'], {'enthalpy', 'true', 'specific_heat', 'true', 'entropy', 'true'}, {'n2'}, {'L1'}), [8 9 10 11], {'R1', 'R2', 'R3', 'R4'})
            with_outputs(item([N 'Transport Properties Sensor (G)'], {'kinematic_viscosity_measure', 'true', 'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'}, {'n2'}, {'L1'}), [12 13 14 15], {'R1', 'R2', 'R3', 'R4'})
            };
        model.output_names = {'mach', 'mdot', 'qdot', 'phi', 'p2', 'T2', 'p0g', 'h2', 'rho2', 'cp2', 's2', 'mu2', 'nu2', 'k2', 'Pr2'};
        model.output_units = {'1', 'kg/s', 'm^3/s', 'W', 'Pa', 'K', 'Pa', 'J/kg', 'kg/m^3', 'J/(kg*K)', 'J/(kg*K)', 'Pa*s', 'm^2/s', 'W/(m*K)', '1'};
    case 'G2'
        % 헬륨과 비슷한 완전 기체 (Gas Properties 블록, n0 묶음 전체).
        % 지정 저장조 n0 (2e5 Pa, 320 K) → 제어 압력 원천 (등엔트로피, u1, 흐름이 뒤집힘) → n1 → 고정 국부 조임 (3e-5 m²)
        % → 3포트 체적실 (A n2, B n3, C n6, 열 h). B → 제어 부피 유량 원천 (실제 조건, u2) → n4 → 유량 센서 (표준 조건)
        % → n5 → 고정 국부 조임 (4e-5 m²) → 대기 저장조 n8. C → 일정 질량 유량 원천 (2e-4 kg/s, 일률 없음) → 대기 저장조 n7.
        % h → 열 저항 → 열 질량 hm. n3에 막음, n6–n0에 무한 저항. 센서: n2–n1 압력·온도 차, n2 절대 압력·온도.
        model.t_end = 2;
        % AbsTol 1e-10 이하에서는 ode15s가 시작 직후 (t ≈ 2.4e-12 s) 최소 걸음에 걸려 멈춘다. 1e-9는 2 s에 끝난다.
        model.abs_tol = '1e-9';
        model.gas = struct('R', 2077, 'Z', 1.02, 'T_ref', 300, 'h_ref', 1.5e6, 'cp', 5193, 'mu', 2e-5, 'k', 0.15, ...
            'T_atm', 300, 'p_atm', 1e5, 'Mach_rev', 2e-3);
        model.inputs = [1.5e5 0.2e5 1 0; 0.5e-3 1e-3 0.5 1];
        p = struct('p0', 2e5, 'T0', 320, 'area_port', 1e-3, 'S_in', 3e-5, 'S_out', 4e-5, 'V', 2e-3, 'pc0', 2e5, 'Tc0', 310, ...
            'mdot_C', 2e-4, 'R_th', 2, 'm_th', 0.2, 'c_th', 500, 'Tm0', 320);
        model.p = p;
        g = model.gas;
        gas_params = {'gas_spec', 'foundation.enum.gas_spec.perfect_gas', 'R', num(g.R), 'R_unit', 'J/(kg*K)', 'Z', num(g.Z), ...
            'T_ref', num(g.T_ref), 'T_ref_unit', 'K', 'h_ref', num(g.h_ref), 'h_ref_unit', 'J/kg', 'cp_ref', num(g.cp), 'cp_ref_unit', 'J/(kg*K)', ...
            'mu_ref', num(g.mu), 'mu_ref_unit', 'Pa*s', 'k_ref', num(g.k), 'k_ref_unit', 'W/(m*K)', 'T_atm', num(g.T_atm), 'T_atm_unit', 'K', ...
            'p_atm', num(g.p_atm), 'p_atm_unit', 'Pa', 'Mach_rev', num(g.Mach_rev)};
        fixed = {'restriction_type', 'foundation.enum.restriction_type.fixed'};
        model.blocks = {
            item([U 'Gas Properties (G)'], gas_params, {'n0'}, {'R1'})
            item([E 'Reservoir (G)'], [{'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p0), 'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(p.T0), 'reservoir_temperature_unit', 'K'}, area('area_A', p.area_port)], {'n0'}, {'L1'})
            with_input(item([S 'Pressure Source (G)'], [area('area_A', p.area_port), area('area_B', p.area_port)], {'n0', 'n1'}, {'L1', 'R1'}), 1, 'L2')
            item([E 'Local Restriction (G)'], [fixed, area('restriction_area', p.S_in), area('area', p.area_port)], {'n1', 'n2'}, {'L1', 'R1'})
            item([E 'Constant Volume Chamber (G)'], [{'num_ports', 'foundation.enum.num_ports.three', 'volume', num(p.V), 'volume_unit', 'm^3'}, area('area_A', p.area_port), area('area_B', p.area_port), area('area_C', p.area_port), high('p_I', p.pc0, 'Pa'), high('T_I', p.Tc0, 'K')], {'n2', 'h', 'n3', 'n6'}, {'L1', 'L2', 'R1', 'R2'})
            with_input(item([S 'Flow Rate Source (G)'], [{'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.actual'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n3', 'n4'}, {'L1', 'R1'}), 2, 'L2')
            with_outputs(item([N 'Flow Rate Sensor (G)'], {'volumetric_flow_measure', 'true', 'volumetric_flow_conditions', 'foundation.enum.volumetric_flow_conditions.standard'}, {'n4', 'n5'}, {'L1', 'R1'}), [1 2 3], {'R2', 'R3', 'R4'})
            item([E 'Local Restriction (G)'], [fixed, area('restriction_area', p.S_out), area('area', p.area_port)], {'n5', 'n8'}, {'L1', 'R1'})
            item([E 'Reservoir (G)'], area('area_A', p.area_port), {'n8'}, {'L1'})
            item([S 'Flow Rate Source (G)'], [{'source_type', 'foundation.enum.constant_controlled.constant', 'mass_flow', num(p.mdot_C), 'mass_flow_unit', 'kg/s', 'power_spec', 'foundation.enum.power_spec.none'}, area('area_A', p.area_port), area('area_B', p.area_port)], {'n6', 'n7'}, {'L1', 'R1'})
            item([E 'Reservoir (G)'], area('area_A', p.area_port), {'n7'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Cap (G)'], {}, {'n3'}, {'L1'})
            item([E 'Infinite Flow Resistance (G)'], {}, {'n6', 'n0'}, {'L1', 'R1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'reference', 'foundation.enum.MeasurementReference.difference', 'temperature', 'true'}, {'n2', 'n1'}, {'L1', 'R1'}), [4 5], {'R2', 'R3'})
            with_outputs(item([N 'Pressure & Temperature Sensor (G)'], {'temperature', 'true'}, {'n2'}, {'L1'}), [6 7], {'R1', 'R2'})
            };
        model.output_names = {'mdot', 'qdot_std', 'phi', 'dp21', 'dT21', 'p2', 'T2'};
        model.output_units = {'kg/s', 'm^3/s', 'W', 'Pa', 'K', 'Pa', 'K'};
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
