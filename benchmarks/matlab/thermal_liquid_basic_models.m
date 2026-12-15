function model = thermal_liquid_basic_models(name)
% 작업 059a: 열액체 기본 망 시험 모델의 매개변수와 Simscape 블록 목록.
% 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍),
%   ports (보존 포트의 절점 이름), handles (보존 포트 핸들 이름: 'L1'은 LConn(1), 'R2'는 RConn(2)),
%   input (입력 신호 번호 배열, 없으면 0), input_handle (입력 핸들 이름 셀 배열), outputs (출력 번호), output_handles.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> u(t) = A sin(2π f t + φ) + b. PS Sine Wave로 넣는다.
% 절점 'ground'는 Absolute Reference (TL)다. 체적실과 열 질량의 시작값은 High 목표로 둔다.

E = 'Thermal Liquid/Elements/';
S = 'Thermal Liquid/Sources/';
N = 'Thermal Liquid/Sensors/';
U = 'Thermal Liquid/Utilities/';
H = 'Thermal/Thermal Elements/';
high = @(variable, value, unit) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17), [variable '_unit'], unit};
num = @(value) num2str(value, 17);
model.name = name;
model.n_out = 201;
model.abs_tol = '1e-13';
switch name
    case 'T1'
        % 기름 물성표 3×3 (공기 1 %, 용해 p_c 2e6 Pa). 모든 상태가 한 칸 (250~350 K, 1e5~1.5e6 Pa) 안에 있다 (1e5 Pa 아래는 같은 칸의 선형 연장).
        % 지정 저장조 n0 (5e5 Pa, 330 K) → 제어 압력 원천 (등엔트로피) → n1 → 유량 센서 → n2
        % → 고정 국부 조임 → 2포트 체적실 (n3, n4, 열 포트 h) → 유동 저항 → 대기 저장조 n5.
        % h → 열 저항 → 열 질량 hm. n3에 막음, n4–n0에 무한 저항.
        % 센서: n3 절대 압력·온도, n4와 절대 기준의 압력·온도 차, n2의 열역학 물성 3개와 수송 물성 4개.
        model.t_end = 2;
        model.fluid = t1_fluid();
        model.inputs = [1.5e5 2e5 0.5 0];
        p = struct('p0', 5e5, 'T0', 330, 'area_in', 1e-3, 'S', 2e-5, 'Cd', 0.7, 'Re_c', 100, 'V', 5e-4, ...
            'pc0', 3e5, 'Tc0', 300, 'dp_nom', 2e5, 'mdot_nom', 0.2, 'R_th', 0.05, 'm_th', 1, 'c_th', 500, 'Tm0', 290);
        model.p = p;
        model.blocks = {
            item([U 'Thermal Liquid Settings (TL)'], settings_params(model.fluid), {'n0'}, {'R1'})
            item([E 'Reservoir (TL)'], {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(p.p0), 'reservoir_pressure_unit', 'Pa', 'reservoir_temperature', num(p.T0), 'area', num(p.area_in)}, {'n0'}, {'L1'})
            with_input(item([S 'Pressure Source (TL)'], {'area', num(p.area_in)}, {'n0', 'n1'}, {'L1', 'R1'}), 1, 'L2')
            with_outputs(item([N 'Flow Rate Sensor (TL)'], {'volumetric_flow_measure', 'true'}, {'n1', 'n2'}, {'L1', 'R1'}), [1 2 3], {'R2', 'R3', 'R4'})
            item([E 'Local Restriction (TL)'], {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', num(p.S), 'area', num(p.area_in), 'Cd', num(p.Cd), 'Re_c', num(p.Re_c)}, {'n2', 'n3'}, {'L1', 'R1'})
            item([E 'Constant Volume Chamber (TL)'], [{'num_ports', 'foundation.enum.num_ports.two', 'volume', num(p.V), 'area_A', num(p.area_in), 'area_B', num(p.area_in)}, high('p_I', p.pc0, 'Pa'), high('T_I', p.Tc0, 'K')], {'n3', 'h', 'n4'}, {'L1', 'L2', 'R1'})
            item([E 'Flow Resistance (TL)'], {'delta_p_nominal', num(p.dp_nom), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_nom), 'area', num(p.area_in)}, {'n4', 'n5'}, {'L1', 'R1'})
            item([E 'Reservoir (TL)'], {'area', num(p.area_in)}, {'n5'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            item([E 'Cap (TL)'], {}, {'n3'}, {'L1'})
            item([E 'Infinite Flow Resistance (TL)'], {}, {'n4', 'n0'}, {'L1', 'R1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n3'}, {'L1'}), [4 5], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'reference', 'foundation.enum.MeasurementReference.difference', 'temperature', 'true'}, {'n4', 'ground'}, {'L1', 'R1'}), [6 7], {'R2', 'R3'})
            item([E 'Absolute Reference (TL)'], {}, {'ground'}, {'L1'})
            with_outputs(item([N 'Thermodynamic Properties Sensor (TL)'], {'internal_energy', 'true', 'specific_heat', 'true'}, {'n2'}, {'L1'}), [8 9 10], {'R1', 'R2', 'R3'})
            with_outputs(item([N 'Transport Properties Sensor (TL)'], {'kinematic_viscosity_measure', 'true', 'thermal_conductivity_measure', 'true', 'prandtl_number_measure', 'true'}, {'n2'}, {'L1'}), [11 12 13 14], {'R1', 'R2', 'R3', 'R4'})
            };
        model.output_names = {'mdot', 'qdot', 'phi', 'p3', 'T3', 'p4', 'T4', 'u2', 'rho2', 'cp2', 'mu2', 'nu2', 'k2', 'Pr2'};
        model.output_units = {'kg/s', 'm^3/s', 'W', 'Pa', 'K', 'Pa', 'K', 'J/kg', 'kg/m^3', 'J/(kg*K)', 'Pa*s', 'm^2/s', 'W/(m*K)', '1'};
    case 'T2'
        % 물 물성표 11×12 (IAPWS-IF97 영역 1과 IAPWS 수송 물성식, benchmarks/data/thermal_liquid_water_iapws.csv).
        % 공기 0.5 %, 용해 없음. 상태가 여러 표 칸을 지난다: T 300~360 K (10 K 칸), p는 5e6 Pa 경계를 넘는다.
        % 입력 저장조 n0 (압력 u1은 핸들 R2, 온도 u2는 R1) → 가변 국부 조임 (면적 u3) → 3포트 체적실 (A n1, B n2, C n3, 열 h)
        % B → 제어 부피 유량 원천 (u4) → n4 → 유량 센서 → 대기 저장조 n5. C → 유동 저항 → 대기 저장조 n6.
        % h → 열 저항 → 열 질량 hm. 센서: n1 게이지 압력·온도, 밀도, 점성 계수·열전도도. n3 절대 압력·온도.
        model.t_end = 4;
        model.abs_tol = '1e-10';
        model.fluid = water_fluid();
        model.inputs = [3e6 4e6 0.5 0; 30 330 0.25 0; 1e-5 3e-5 1 0; 0.5e-4 1e-4 0.5 1];
        p = struct('area_in', 1e-3, 'Cd', 0.64, 'Re_c', 150, 'V', 1e-3, 'pc0', 4e6, 'Tc0', 320, ...
            'dp_nom', 5e6, 'mdot_nom', 0.3, 'R_th', 0.05, 'm_th', 2, 'c_th', 500, 'Tm0', 300);
        model.p = p;
        model.blocks = {
            item([U 'Thermal Liquid Settings (TL)'], settings_params(model.fluid), {'n0'}, {'R1'})
            with_input(item([E 'Reservoir (TL)'], {'pressure_input', 'true', 'temperature_input', 'true', 'area', num(p.area_in)}, {'n0'}, {'L1'}), [1 2], {'R2', 'R1'})
            with_input(item([E 'Local Restriction (TL)'], {'max_area', '1e-4', 'area', num(p.area_in), 'Cd', num(p.Cd), 'Re_c', num(p.Re_c)}, {'n0', 'n1'}, {'L1', 'R1'}), 3, {'L2'})
            item([E 'Constant Volume Chamber (TL)'], [{'num_ports', 'foundation.enum.num_ports.three', 'volume', num(p.V), 'area_A', num(p.area_in), 'area_B', num(p.area_in), 'area_C', num(p.area_in)}, high('p_I', p.pc0, 'Pa'), high('T_I', p.Tc0, 'K')], {'n1', 'h', 'n2', 'n3'}, {'L1', 'L2', 'R1', 'R2'})
            with_input(item([S 'Flow Rate Source (TL)'], {'flow_type', 'foundation.enum.mass_volumetric_flow.volumetric', 'area', num(p.area_in)}, {'n2', 'n4'}, {'L1', 'R1'}), 4, {'L2'})
            with_outputs(item([N 'Flow Rate Sensor (TL)'], {}, {'n4', 'n5'}, {'L1', 'R1'}), [1 2], {'R2', 'R3'})
            item([E 'Reservoir (TL)'], {'area', num(p.area_in)}, {'n5'}, {'L1'})
            item([E 'Flow Resistance (TL)'], {'delta_p_nominal', num(p.dp_nom), 'delta_p_nominal_unit', 'Pa', 'mdot_nominal', num(p.mdot_nom), 'area', num(p.area_in)}, {'n3', 'n6'}, {'L1', 'R1'})
            item([E 'Reservoir (TL)'], {'area', num(p.area_in)}, {'n6'}, {'L1'})
            item([H 'Thermal Resistance'], {'resistance', num(p.R_th)}, {'h', 'hm'}, {'L1', 'R1'})
            item([H 'Thermal Mass'], [{'mass', num(p.m_th), 'sp_heat', num(p.c_th)}, high('T', p.Tm0, 'K')], {'hm'}, {'L1'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'pressure_spec', 'foundation.enum.PressureMeasementSpec.Gauge', 'temperature', 'true'}, {'n1'}, {'L1'}), [3 4], {'R1', 'R2'})
            with_outputs(item([N 'Thermodynamic Properties Sensor (TL)'], {}, {'n1'}, {'L1'}), 5, {'R1'})
            with_outputs(item([N 'Transport Properties Sensor (TL)'], {'thermal_conductivity_measure', 'true'}, {'n1'}, {'L1'}), [6 7], {'R1', 'R2'})
            with_outputs(item([N 'Pressure & Temperature Sensor (TL)'], {'temperature', 'true'}, {'n3'}, {'L1'}), [8 9], {'R1', 'R2'})
            };
        model.output_names = {'mdot', 'phi', 'p1g', 'T1', 'rho1', 'mu1', 'k1', 'p3', 'T3'};
        model.output_units = {'kg/s', 'W', 'Pa', 'K', 'kg/m^3', 'Pa*s', 'W/(m*K)', 'Pa', 'K'};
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

function fluid = t1_fluid()
% 행: 온도 250, 350, 450 K. 열: 압력 1e5, 1.5e6, 5e7 Pa. SI 단위.
fluid.T = [250 350 450];
fluid.p = [1e5 1.5e6 5e7];
fluid.rho = [905 906 930; 840 841.5 870; 775 777 810];
fluid.beta = [1.8e9 1.85e9 2.6e9; 1.5e9 1.55e9 2.3e9; 1.2e9 1.25e9 2.0e9];
fluid.alpha = [6.8e-4 6.7e-4 5.5e-4; 7.4e-4 7.3e-4 6.0e-4; 8.2e-4 8.1e-4 6.6e-4];
fluid.u = [-90e3 -90.5e3 -100e3; 105e3 104e3 92e3; 310e3 309e3 296e3];
fluid.cp = [1900 1898 1880; 2050 2048 2030; 2220 2218 2200];
fluid.nu = [2e-4 2.05e-4 3e-4; 1.2e-5 1.22e-5 1.6e-5; 2.5e-6 2.55e-6 3.2e-6];
fluid.k = [0.140 0.141 0.150; 0.132 0.133 0.142; 0.124 0.125 0.134];
fluid.T_atm = 293.15;
fluid.p_atm = 101325;
fluid.air_fraction = 0.01;
fluid.R_air = 287;
fluid.dissolution = true;
fluid.p_crit = 2e6;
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
