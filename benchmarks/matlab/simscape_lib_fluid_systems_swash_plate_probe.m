function results = simscape_lib_fluid_systems_swash_plate_probe(output_folder)
% 작업 503g (lib_fluid_systems): Swash Plate의 구동기 속도, 회전자 각속도, 피스톤 힘을 강제하고 운동과 힘을 잰다 (블랙박스 탐침).
% 사용: simscape_lib_fluid_systems_swash_plate_probe() -> benchmarks/data/simscape_lib_fluid_systems_swash_plate_probe_<경우>.csv
%       results = simscape_lib_fluid_systems_swash_plate_probe([]) -> CSV를 쓰지 않는다.
% 포트 (R2026a에서 확인): LConn [A P] (병진: A 구동기, P 피스톤), RConn [S] (회전축).
% CSV의 input 열은 피스톤 힘 [N], 구동기 속도 [m/s], 각속도 [rad/s]다. 1 s마다 세 시각 (0.35, 0.6, 0.9 s)에서 읽는다.
% 맞춘 식 (배정밀도 반올림 수준). x 구동기 변위, L_a actuator_arm, r pitch_radius, h h_offset, th 회전자 각.
%   v_P = (r/L_a)(x w sin th - v_A cos th) - h (x/L_a)/sqrt(1 + (x/L_a)^2) v_A/L_a, 판 각 = atan(|x|/L_a).
%   F_A = [(r/L_a) cos th + h (x/L_a)/sqrt(1 + (x/L_a)^2)/L_a] F_P, torque = -(r/L_a) x sin th F_P + mu r^2 w.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
start = {'rotor_angle_specify', 'on', 'rotor_angle_priority', 'High', 'rotor_angle', '0.3', 'actuator_displacement_specify', 'on', ...
    'actuator_displacement_priority', 'High', 'actuator_displacement', '0.004'};
inputs = [100 0.001 1; 100 0.002 1; -50 0.02 -2; 30 0 1; 0 -0.03 5; 200 0.01 0; -300 -0.02 3; 50 0.05 -4; 10 0 20];
cases = {'default', start; 'other', [start, {'actuator_arm', '0.08', 'pitch_radius', '0.03', 'h_offset', '0.012', 'mu_visc', '20'}]};
results = struct();
for n = 1:size(cases, 1)
    spec = struct();
    spec.block = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Swash Plate';
    spec.params = cases{n, 2};
    spec.fluid = {};
    spec.ports = {{'L2', 'force', 1}, {'L1', 'velocity', 2}, {'R1', 'omega', 3}};
    spec.inputs = inputs;
    spec.read_offsets = [0.35 0.6 0.9];
    data = simscape_block_probe(spec);
    results.(cases{n, 1}) = data;
    if ~isempty(output_folder)
        file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_swash_plate_probe_' cases{n, 1} '.csv']), 'w');
        fprintf(file_id, '%s\n', strjoin(data.names, ','));
        fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data.values, 2)), ',') '\n'], data.values');
        fclose(file_id);
    end
end
end
