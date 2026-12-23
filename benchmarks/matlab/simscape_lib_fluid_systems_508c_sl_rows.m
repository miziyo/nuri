% 508c-2: System-Level Heat Exchanger (MA-MA) 또는 (TL-MA) 탐침 행. 변수 kind ('MAMA' 또는 'TLMA')를 먼저 정한다.
% 행의 꼴은 508b G-G 묶음과 같다. 유량 배수 k에 대해 m = 0.1 k kg/s. 쪽 2는 B2 -> A2로 흐른다 (m2 < 0이 정방향 역류 배치).
simscape_lib_fluid_systems_508c_setup;
E = 'fluids.heat_exchangers.enum.';
if strcmp(kind, 'MAMA')
    blk = 'Moist Air/System-Level Heat Exchanger (MA-MA)';
    med = {'MA', 'MA'};
    s1 = 'MA1';
    s2 = 'MA2';
    dp = [0.001 0.001];
    fa = [E 'SystemLevelFlowArrangementMAMA.'];
    oc = [E 'SystemLevelOperatingConditionMAMA.'];
else
    blk = 'Thermal Liquid - Moist Air/System-Level Heat Exchanger (TL-MA)';
    med = {'TL', 'MA'};
    s1 = 'TL';
    s2 = 'MA';
    dp = [0.01 0.001];
    fa = [E 'SystemLevelFlowArrangementTLMA.'];
    oc = [E 'SystemLevelOperatingConditionTLMA.'];
end
P0 = 0.101325;
base = struct('blk', blk, 'med', {med}, 'params', {{}}, 'm', [0.1 -0.1], 'T', [333.15 293.15], 'p', [P0 P0], 'dp', dp, ...
    'RH', [0.5 0.5], 'stop', 600, 'nuri_ma', true);
T0 = [333.15 293.15];
H0 = [0.5 0.5];
st = 600;
% 행: tag, params, m [kg/s] (쪽 2 음수 = B2 입구), T, RH, stop, nuri_ma (빈 값이면 참)
rows = {
 'nominal_counter',  {'flow_arrangement', [fa 'Counter']}, [0.1 -0.1], T0, H0, st, []
 'nominal_parallel', {'flow_arrangement', [fa 'Parallel']}, [0.1 -0.1], T0, H0, st, []
 'nominal_cross',    {'flow_arrangement', [fa 'Cross']}, [0.1 -0.1], T0, H0, st, []
 'm1x0.3', {}, [0.03 -0.1], T0, H0, st, []
 'm1x0.5', {}, [0.05 -0.1], T0, H0, st, []
 'm1x2',   {}, [0.2 -0.1], T0, H0, st, []
 'm1x3',   {}, [0.3 -0.1], T0, H0, st, []
 'm2x0.3', {}, [0.1 -0.03], T0, H0, st, []
 'm2x0.5', {}, [0.1 -0.05], T0, H0, st, []
 'm2x2',   {}, [0.1 -0.2], T0, H0, st, []
 'm2x3',   {}, [0.1 -0.3], T0, H0, st, []
 'a2=0.046_nominal',  {['a_' s2], '0.046'}, [0.1 -0.1], T0, H0, st, []
 'a2=0.046_m1x0.5',   {['a_' s2], '0.046'}, [0.05 -0.1], T0, H0, st, []
 'a1=0.046_m1x0.5',   {['a_' s1], '0.046'}, [0.05 -0.1], T0, H0, st, []
 'b1=b2=0.6_m1x0.5',  {['b_' s1], '0.6', ['b_' s2], '0.6'}, [0.05 -0.1], T0, H0, st, []
 'c1=c2=0.4_m1x0.5',  {['c_' s1], '0.4', ['c_' s2], '0.4'}, [0.05 -0.1], T0, H0, st, []
 'heating_Tin1nom=293.15_Tin2nom=333.15', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.1 -0.1], [293.15 333.15], H0, st, []
 'reverse_m1<0', {}, [-0.1 -0.1], T0, H0, st, []
 'reverse_m2>0', {}, [0.1 0.1], T0, H0, st, []
 'T1in=353',  {}, [0.1 -0.1], [353.15 293.15], H0, st, []
 'Q_nominal=3', {'Q_nominal', '3'}, [0.1 -0.1], T0, H0, st, []
 'simscape_default_table_nominal', {}, [0.1 -0.1], T0, H0, st, false
 'simscape_default_table_m1x0.3', {}, [0.03 -0.1], T0, H0, st, false
};
% 출구 온도 지정 행. TL-MA에서 TL 출구 323.15 K는 공기 출구가 TL 입구보다 뜨거워져 거부되므로 330.15, 328.15 K를 쓴다.
if strcmp(kind, 'MAMA')
    tout = {'323.15', '313.15'};
else
    tout = {'330.15', '328.15'};
end
for i = 1:numel(tout)
    rows(end+1, :) = {['outlet_Tout=' tout{i}], {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition'], ['T_out_nominal_' s1], tout{i}}, [0.1 -0.1], T0, H0, st, []}; %#ok<SAGROW>
end
% 습도 행: 각 쪽 입구 상대 습도 0, 0.5, 0.9 (MA 쪽만 의미가 있다).
for h = [0 0.9]
    if strcmp(kind, 'MAMA')
        rows(end+1, :) = {sprintf('RH1=%g', h), {}, [0.1 -0.1], T0, [h 0.5], st, []}; %#ok<SAGROW>
    end
    rows(end+1, :) = {sprintf('RH2=%g', h), {}, [0.1 -0.1], T0, [0.5 h], st, []}; %#ok<SAGROW>
end
% 이슬점 아래 벽 (응축) 행: MA 쪽이 뜨겁고 습하며, 다른 쪽이 차갑다.
if strcmp(kind, 'MAMA')
    rows(end+1, :) = {'cond_RH1=0.9_T=313/283', {}, [0.1 -0.1], [313.15 283.15], [0.9 0.5], st, []};
    rows(end+1, :) = {'cond_RH1=0.9_T=313/283_m1x0.3', {}, [0.03 -0.1], [313.15 283.15], [0.9 0.5], st, []};
    rows(end+1, :) = {'cond_RH1=0.9_T=313/283_m2x3', {}, [0.1 -0.3], [313.15 283.15], [0.9 0.5], st, []};
    rows(end+1, :) = {'cond_RH1=0.5_T=313/283', {}, [0.1 -0.1], [313.15 283.15], [0.5 0.5], st, []};
    rows(end+1, :) = {'cond_heating_RH2=0.9_T=283/313', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.1 -0.1], [283.15 313.15], [0.5 0.9], st, []};
    rows(end+1, :) = {'cond_fraction_entrained1=0.5', {['fraction_entrained_' s1], '0.5'}, [0.1 -0.1], [313.15 283.15], [0.9 0.5], st, []};
    rows(end+1, :) = {'cond_RH_ws1=0.9', {['RH_ws_' s1], '0.9'}, [0.1 -0.1], [313.15 283.15], [0.9 0.5], st, []};
else
    % TL 쪽이 찬물, MA 쪽이 습한 공기.
    rows(end+1, :) = {'cond_heating_RH2=0.9_T=283/313', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.1 -0.1], [283.15 313.15], [0 0.9], st, []};
    rows(end+1, :) = {'cond_heating_RH2=0.9_T=283/313_m2x0.3', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.1 -0.03], [283.15 313.15], [0 0.9], st, []};
    rows(end+1, :) = {'cond_heating_RH2=0.9_T=283/313_m1x3', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.3 -0.1], [283.15 313.15], [0 0.9], st, []};
    rows(end+1, :) = {'cond_heating_RH2=0.5_T=283/313', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15'}, [0.1 -0.1], [283.15 313.15], [0 0.5], st, []};
    rows(end+1, :) = {'cond_default_params_T=283/313_RH2=0.9', {}, [0.1 -0.1], [283.15 313.15], [0 0.9], st, []};
    rows(end+1, :) = {'cond_fraction_entrained=0.5', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15', ['fraction_entrained_' s2], '0.5'}, [0.1 -0.1], [283.15 313.15], [0 0.9], st, []};
    rows(end+1, :) = {'cond_RH_ws=0.9', {['operating_condition_' s1], [oc 'Heating'], ['T_in_nominal_' s1], '293.15', ['T_in_nominal_' s2], '333.15', ['RH_ws_' s2], '0.9'}, [0.1 -0.1], [283.15 313.15], [0 0.9], st, []};
end
simscape_lib_fluid_systems_508c_batch(base, rows, ['r508c_sl_' kind '.csv']);
