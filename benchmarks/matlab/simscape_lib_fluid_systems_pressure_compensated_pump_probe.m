function results = simscape_lib_fluid_systems_pressure_compensated_pump_probe(output_folder)
% 작업 503g (lib_fluid_systems): Pressure-Compensated Pump (IL)의 제어 압력, 양 포트 압력, 각속도를 강제하고 용량, 유량, 토크를 잰다 (블랙박스 탐침).
% 사용: simscape_lib_fluid_systems_pressure_compensated_pump_probe() -> benchmarks/data/simscape_lib_fluid_systems_pressure_compensated_pump_probe_<경우>.csv
%       results = simscape_lib_fluid_systems_pressure_compensated_pump_probe([]) -> CSV를 쓰지 않는다.
% 포트 (R2026a에서 확인): LConn [X Y B], RConn [R C A]. 제어 압력은 p_X − p_Y다.
% CSV의 input 열은 p_X, p_Y, p_A, p_B [Pa], 각속도 [rad/s]다.
% 맞춘 식 (배정밀도 반올림 수준): D = D_max - (D_max - D_min) l_s, l = (p_X - p_Y - p_set)/p_range를 0..1로 자르고
%   Valve Plate Orifice와 같은 매끈 처리를 한다. 동특성을 켜면 제어 압력이 1차 지연 (tau)을 지난 뒤 이 식에 들어간다 (정상 상태에서 시작).
%   손실은 Variable-Displacement Pump (IL)와 같다. 용량 문턱은 D_min/2다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
oil = {'rho_L_atm', '870', 'beta_L_atm', '1.5e9', 'beta_L_atm_unit', 'Pa', 'nu_atm', '2e-5', 'nu_atm_unit', 'm^2/s', 'air_fraction', '0'};
nominal = 1800 * pi / 30;
% 제어 압력 줄: 설정 10 MPa, 범위 0.6 MPa 근처를 조밀하게.
control = 1e6 * [-2 0 5 9 9.5 9.8 9.9:0.01:10.8 11 12 15]';
one = ones(size(control));
control_inputs = [1e6 + control, 1e6 * one, 1e6 * one, 5e6 * one, nominal * one];
% 손실 격자: 용량 (제어 압력), 압력 차, 각속도.
[dc, dp, w] = ndgrid(1e6 * [0 10.2 10.4 11], 1e6 * [-10 -1 -0.001 0 0.001 0.01 1 10], nominal * [-1 -0.05 0 0.01 0.05 0.2 1 1.5]);
low = 20e6;
loss_inputs = [low + dc(:), low * ones(numel(dc), 1), low * ones(numel(dc), 1), low + dp(:), w(:)];
other = {'displacement_max', '25', 'displacement_min', '2', 'p_set_differential', '8', 'p_range', '1', 'smoothing_factor', '0.3', ...
    'displacement_nominal', '28', 'omega_nominal', '1500', 'p_nominal', '12', 'vol_eff_nominal', '0.9', 'no_load_torque', '0.4', ...
    'mech_eff_nominal', '0.85', 'pressure_threshold', '0.02', 'omega_threshold', '150'};
other_inputs = control_inputs;
other_inputs(:, 1) = 1e6 + 1e6 * linspace(-1, 12, numel(control))';
enum = 'fluids.isothermal_liquid.pumps_motors.enum.pump_motor_loss_spec.';
% 동특성: 제어 압력 계단. 1 s마다 다섯 시각에서 읽는다 (앞 0.3 s는 직선).
steps = 1e6 * [0; 10.3; 10.6; 10.1; 0];
dynamic_inputs = [1e6 + steps, 1e6 * ones(5, 1), 1e6 * ones(5, 1), 5e6 * ones(5, 1), nominal * ones(5, 1)];
cases = {
    'control', {}, control_inputs, 0.5
    'control_sharp', {'smoothing_factor', '0'}, control_inputs, 0.5
    'loss_analytical', {}, loss_inputs, 0.5
    'other', other, other_inputs, 0.5
    'loss_other', other, loss_inputs, 0.5
    'loss_table_efficiency', {'leakage_friction_spec', [enum 'table_efficiency']}, loss_inputs, 0.5
    'loss_table_efficiency_minimum', {'leakage_friction_spec', [enum 'table_efficiency'], 'displacement_min', '2'}, loss_inputs, 0.5
    'loss_table_loss', {'leakage_friction_spec', [enum 'table_loss']}, loss_inputs, 0.5
    'dynamics', {'displacement_dynamics', 'true', 'tau', '0.1'}, dynamic_inputs, [0.1 0.3 0.4 0.6 0.95]
    'dynamics_start', {'displacement_dynamics', 'true', 'tau', '0.1'}, repmat([11.3e6 1e6 1e6 5e6 nominal], 2, 1), [0 0.05 0.1 0.2 0.5 0.95]
    };
results = struct();
for n = 1:size(cases, 1)
    spec = struct();
    spec.block = sprintf('SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Pressure-Compensated\nPump (IL)');
    spec.params = cases{n, 2};
    spec.fluid = oil;
    spec.ports = {{'L1', 'IL', 1}, {'L2', 'IL', 2}, {'R3', 'IL', 3}, {'L3', 'IL', 4}, {'R1', 'omega', 5}, {'R2', 'ground_r'}};
    spec.inputs = cases{n, 3};
    spec.read_offsets = cases{n, 4};
    data = simscape_block_probe(spec);
    results.(cases{n, 1}) = data;
    if ~isempty(output_folder)
        file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_pressure_compensated_pump_probe_' cases{n, 1} '.csv']), 'w');
        fprintf(file_id, '%s\n', strjoin(data.names, ','));
        fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data.values, 2)), ',') '\n'], data.values');
        fclose(file_id);
    end
end
end
