% 508e 공통 준비: 508c 준비 (Nuri 물 표 HXI_TLSET, Nuri 습공기 표 HX8C_MASET)에 더해
% Nuri R-134a 표 (packages/NuriNetwork/src/lib_fluid_systems/predefined_fluids/two_phase_r134a.csv)를
% Two-Phase Fluid Properties (2P) 블록 매개변수 HX8E_2PSET로 기본 작업공간에 둔다.
% 표 파일: 줄마다 "이름,값,...". T, v, s, nu, k, Pr는 50줄 (액체 25줄, 증기 25줄) × 압력 60열이다.
% 정규화 내부 에너지 격자는 액체 -1..0, 증기 1..2의 등간격 25점이다 (Nuri read_two_phase_table_file과 같다).
% 대기압 101325 Pa, 역류 압력 q_rev 0.01 Pa (Nuri two_phase_predefined_fluid 기본값과 같다).
simscape_lib_fluid_systems_508c_setup;
here = fileparts(mfilename('fullpath'));
load_system('fl_lib');
file = fullfile(here, '..', '..', 'packages', 'NuriNetwork', 'src', 'lib_fluid_systems', 'predefined_fluids', 'two_phase_r134a.csv');
lines = splitlines(fileread(file));
rows = containers.Map();
for i = 1:numel(lines)
    line = strtrim(lines{i});
    if isempty(line) || startsWith(line, '#')
        continue
    end
    parts = split(line, ',');
    key = parts{1};
    values = str2double(parts(2:end))';
    if isKey(rows, key)
        rows(key) = [rows(key); values];
    else
        rows(key) = values;
    end
end
liquid_count = 25;
ms = @(x) mat2str(x, 17);
liq = @(key) ms(table_rows(rows, key, 1:liquid_count));
vap = @(key) ms(table_rows(rows, key, liquid_count + 1:size(rows(key), 1)));
vapor_count = size(rows('T'), 1) - liquid_count;
twop = {'u_min', ms(rows('minimum_internal_energy_J_kg')), 'u_min_unit', 'J/kg', ...
    'u_max', ms(rows('maximum_internal_energy_J_kg')), 'u_max_unit', 'J/kg', ...
    'p_TLU', ms(rows('pressures_Pa')), 'p_TLU_unit', 'Pa', ...
    'p_crit', ms(rows('critical_pressure_Pa')), 'p_crit_unit', 'Pa', 'p_atm', '101325', 'p_atm_unit', 'Pa', 'q_rev', '0.01', 'q_rev_unit', 'Pa', ...
    'unorm_liq', ms(linspace(-1, 0, liquid_count)'), 'unorm_vap', ms(linspace(1, 2, vapor_count)'), ...
    'v_liq', liq('v'), 'v_liq_unit', 'm^3/kg', 'v_vap', vap('v'), 'v_vap_unit', 'm^3/kg', ...
    's_liq', liq('s'), 's_liq_unit', 'J/(kg*K)', 's_vap', vap('s'), 's_vap_unit', 'J/(kg*K)', ...
    'T_liq', liq('T'), 'T_liq_unit', 'K', 'T_vap', vap('T'), 'T_vap_unit', 'K', ...
    'nu_liq', liq('nu'), 'nu_liq_unit', 'm^2/s', 'nu_vap', vap('nu'), 'nu_vap_unit', 'm^2/s', ...
    'k_liq', liq('k'), 'k_liq_unit', 'W/(m*K)', 'k_vap', vap('k'), 'k_vap_unit', 'W/(m*K)', ...
    'Pr_liq', liq('Pr'), 'Pr_vap', vap('Pr'), ...
    'u_sat_liq', ms(rows('saturated_liquid_energy_J_kg')), 'u_sat_liq_unit', 'J/kg', ...
    'u_sat_vap', ms(rows('saturated_vapor_energy_J_kg')), 'u_sat_vap_unit', 'J/kg'};
assignin('base', 'HX8E_2PSET', twop);

function M = table_rows(rows, key, index)
% 표 이름 key의 행 index를 꺼낸다.
all_rows = rows(key);
M = all_rows(index, :);
end
