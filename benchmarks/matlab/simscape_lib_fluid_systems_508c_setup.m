% 508c 공통 준비: Nuri 물 표 (TL Settings 매개변수)와 Nuri 습공기 표 (Moist Air Properties 매개변수)를 기본 작업공간에 둔다.
here = fileparts(mfilename('fullpath'));
load_system('fl_lib'); load_system('SimscapeFluids_lib'); load_system('nesl_utility');
% 물 표 CSV (열: T K, p Pa, rho, beta, alpha, u, cp, nu, k)는 저장소에 없다. NuriNetwork의 air_free_water()와 같은 격자
% (T 273.16:10:373.16 K, p [0.01 0.1 5:5:50] MPa)로 Julia에서 만들어 기본 작업공간 변수 NURI_WATER_TL_CSV에 경로를 둔다.
D = readmatrix(evalin('base', 'NURI_WATER_TL_CSV'));
TT = unique(D(:,1)); PP = unique(D(:,2)); nT = numel(TT); nP = numel(PP);
G = @(k) reshape(D(:,k), nT, nP); ms = @(x) mat2str(x, 17);
tl = {'table_dimensions','foundation.enum.table_dimensions_TL.two_dimensional','T_TLU',ms(TT),'T_TLU_unit','K','p_TLU',ms(PP'/1e6),'p_TLU_unit','MPa','rho_TLU',ms(G(3)),'rho_TLU_unit','kg/m^3','beta_TLU',ms(G(4)),'beta_TLU_unit','Pa','alpha_TLU',ms(G(5)),'alpha_TLU_unit','1/K','u_TLU',ms(G(6)),'u_TLU_unit','J/kg','cp_TLU',ms(G(7)),'cp_TLU_unit','J/(kg*K)','nu_TLU',ms(G(8)),'nu_TLU_unit','m^2/s','k_TLU',ms(G(9)),'k_TLU_unit','W/(m*K)','pT_validity_TLU',ms(ones(nT,nP)),'T_atm','293.15','p_atm','0.101325'};
assignin('base', 'HXI_TLSET', tl);
addpath(here);
ref = moist_air_basic_models('P0');
assignin('base', 'HX8C_MASET', ref.blocks{1}.params);
