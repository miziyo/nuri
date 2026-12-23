function results = simscape_lib_fluid_systems_jet_pump_probe(output_folder, case_names)
% 작업 503f (lib_fluid_systems): Jet Pump (IL), (TL)의 세 포트 압력을 강제하고 정상 유량을 잰다 (블랙박스 탐침).
% 사용: simscape_lib_fluid_systems_jet_pump_probe() -> benchmarks/data/simscape_lib_fluid_systems_jet_pump_probe_<경우>.csv
%       results = simscape_lib_fluid_systems_jet_pump_probe([], names) -> 고른 경우만 풀고 CSV를 쓰지 않는다.
% 포트 (R2026a에서 확인): LConn [A S], RConn [B]. A는 구동 (노즐), S는 흡입, B는 출구다. 유량은 모두 블록으로 들어가면 양이다.
% 맞춘 식 (IL 압력 잔차 1e-8 Pa 이하). A_T = A_N/(노즐 비), A_S = A_T - A_N, a = 확산부 비, r = (rho_A + rho_N)/2 (모든 식에서 같다).
%   s(m, A) = m sqrt(m^2 + m_c^2), m_c = 100 r nu A/D_h, D_h = sqrt(4A/pi).
%   p_A - p_N = [m_A^2/2 + (1/2 + K_N) s(m_A, A_N)]/(2 r A_N^2), 흡입도 같은 꼴 (m_S, A_S, K_S).
%   p_B - p_N = [2 (A_T/A_N) m_A^2 + 2 (A_T/A_S) m_S^2 - (1 + a^2) m_o^2 - (K_T + K_D) s(m_o, A_T)]/(2 r A_T^2), m_o = m_A + m_S.
%   이렇게 구한 p_N이 p_nozzle_min보다 낮으면 p_N = p_nozzle_min이고 출구 식은 쓰지 않는다.
%   TL: h(T_N, p_N) = h_A. 나가는 포트의 에너지 유량은 m (u_out + p/rho)이고 u_out은 나가는 포트끼리 같다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = probe_cases();
if nargin >= 2 && ~isempty(case_names)
    cases = cases(ismember({cases.name}, case_names));
end
results = struct();
for n = 1:numel(cases)
    data = simscape_block_probe(cases(n));
    results.(cases(n).name) = data;
    if nargin < 2
        path = fullfile(output_folder, ['simscape_lib_fluid_systems_jet_pump_probe_' cases(n).name '.csv']);
        file_id = fopen(path, 'w');
        fprintf(file_id, '%s\n', strjoin(data.names, ','));
        fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data.values, 2)), ',') '\n'], data.values');
        fclose(file_id);
    end
end
end

function cases = probe_cases()
IL = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Jet Pump (IL)';
TL = 'SimscapeFluids_lib/Thermal Liquid/Pumps & Motors/Jet Pump (TL)';
oil = {'rho_L_atm', '870', 'beta_L_atm', '1.5e9', 'beta_L_atm_unit', 'Pa', 'nu_atm', '2e-5', 'nu_atm_unit', 'm^2/s', ...
    'air_fraction', '0'};
soft = oil;
soft{4} = '5e7';     % 밀도가 압력에 따라 크게 달라져 어느 밀도를 쓰는지 가른다.
other = {'nozzle_area', '2e-4', 'area_ratio_nozzle_throat', '0.4', 'area_ratio_diffuser', '0.3', 'loss_coeff_nozzle', '0.2', ...
    'loss_coeff_secondary', '0.3', 'loss_coeff_throat', '0.45', 'loss_coeff_diffuser', '0.25'};
levels = 1e6 * [0.3 1 1.3 3 6];
[a, s, b] = ndgrid(levels, levels, levels);
grid = [a(:), s(:), b(:)];
% 1 MPa 근처의 작은 압력 차.
small = 1e6 + [0 0 0; 1 0 0; 10 0 0; 100 0 0; 0 10 0; 0 100 0; 0 0 10; 0 0 100; 100 100 0; -100 0 0; 0 -100 0; 1e3 0 0; 0 1e3 0; ...
    0 0 1e3; 1e4 0 0; 0 1e4 0; 0 0 1e4];
il_ports = {{'L1', 'IL', 1}, {'L2', 'IL', 2}, {'R1', 'IL', 3}};
tl_ports = {{'L1', 'TL', [1 4]}, {'L2', 'TL', [2 5]}, {'R1', 'TL', [3 6]}};
temperatures = repmat([293.15 313.15 333.15], size(grid, 1), 1);
item = @(name, block, params, fluid, ports, inputs) struct('name', name, 'block', block, 'params', {params}, 'fluid', {fluid}, ...
    'ports', {ports}, 'inputs', inputs);
cases = [
    item('IL_default', IL, {}, oil, il_ports, grid)
    item('IL_soft', IL, {}, soft, il_ports, grid)
    item('IL_other', IL, other, soft, il_ports, grid)
    item('IL_small', IL, {}, oil, il_ports, small)
    item('TL_default', TL, {}, {}, tl_ports, [grid, temperatures])
    item('TL_other', TL, other, {}, tl_ports, [grid, temperatures])
    ];
end
