function results = simscape_lib_fluid_systems_valve_plate_orifice_probe(output_folder)
% 작업 503g (lib_fluid_systems): Valve Plate Orifice (IL)의 회전각 신호와 두 포트 압력을 강제하고 열림 면적과 유량을 잰다 (블랙박스 탐침).
% 사용: simscape_lib_fluid_systems_valve_plate_orifice_probe() -> benchmarks/data/simscape_lib_fluid_systems_valve_plate_orifice_probe_<경우>.csv
%       results = simscape_lib_fluid_systems_valve_plate_orifice_probe([]) -> CSV를 쓰지 않는다.
% 포트 (R2026a에서 확인): LConn [G A] (G 회전각 신호 입력 [rad], A 액체), RConn [B].
% CSV의 input 열은 p_A [Pa], p_B [Pa], 회전각 [rad]다.
% 맞춘 식 (배정밀도 반올림 수준). a = mod(G + phase_angle, 2 pi), d 구멍 지름, R 피치 반지름, W = 2 asin(d/(2R)).
%   열림 비 l_o = 1 - (press_angle + W/2 - a)/W, 닫힘 비 l_c = 1 - (a - (pi - W))/W를 0..1로 자르고 매끈하게 한다.
%   z = 2R sin((1 - l) W/2)/d, 겹침 비 g = (2/pi)(acos z - z sqrt(1 - z^2)), 면적 = area_leak + (pi d^2/4) min(g_o, g_c).
%   매끈 처리 (f = smoothing_factor, c = 1 - f/2): l < f/2이면 l^2/(f c), l > 1 - f/2이면 1 - (1 - l)^2/(f c), 그 사이 (l - f/4)/c.
%   유량: m = Cd S sqrt(2 r) dp/(dp^2 + dp_c^2)^(1/4), dp_c = pi/(8 S r) (r nu Re_c/Cd)^2, r = (rho_A + rho_B)/2.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
oil = {'rho_L_atm', '870', 'beta_L_atm', '1.5e9', 'beta_L_atm_unit', 'Pa', 'nu_atm', '2e-5', 'nu_atm_unit', 'm^2/s', 'air_fraction', '0'};
angles = [-0.5:0.1:-0.1, 0:0.01:0.4, 0.5:0.25:2.75, 2.8:0.01:3.5, 3.6:0.4:6, 6.1:0.02:6.6]';
sweep = [2e6 * ones(size(angles)), 1e6 * ones(size(angles)), angles];
% 압력 차 줄: 다 열림 (1.5 rad), 일부 열림 (0.08 rad), 닫힘 (4.5 rad).
drops = [0 1 10 100 1e3 1e4 1e5 1e6 -10 -1e3 -1e5]';
flow = [];
for angle = [1.5 0.08 4.5]
    flow = [flow; 1e6 + drops, 1e6 * ones(size(drops)), angle * ones(size(drops))]; %#ok<AGROW>
end
other = {'piston_pitch_radius', '0.04', 'orifice_diameter', '0.006', 'press_angle', '0.1', 'phase_angle', '0.7', 'area_leak', '1e-8'};
cases = {
    'default', {}, sweep
    'sharp', {'smoothing_factor', '0'}, sweep
    'other', [other, {'smoothing_factor', '0'}], [sweep(:, 1:2), angles - 0.7]
    'smooth', {'smoothing_factor', '0.2'}, sweep
    'flow', {}, flow
    };
results = struct();
for n = 1:size(cases, 1)
    spec = struct();
    spec.block = sprintf('SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Valve Plate Orifice\n(IL)');
    spec.params = cases{n, 2};
    spec.fluid = oil;
    spec.ports = {{'L1', 'signal', 3, 'rad'}, {'L2', 'IL', 1}, {'R1', 'IL', 2}};
    spec.inputs = cases{n, 3};
    data = simscape_block_probe(spec);
    results.(cases{n, 1}) = data;
    if ~isempty(output_folder)
        file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_valve_plate_orifice_probe_' cases{n, 1} '.csv']), 'w');
        fprintf(file_id, '%s\n', strjoin(data.names, ','));
        fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data.values, 2)), ',') '\n'], data.values');
        fclose(file_id);
    end
end
end
