% 508d: Heat Exchanger (TL-MA)와 Cooling Tower (TL-MA) 정상 상태 탐침 행. 변수 kind ('HX' 또는 'CT')를 먼저 정한다.
% 회로와 열 이름은 simscape_lib_fluid_systems_508d_probe.m 머리말을 본다.
% 행: tag, params, m [kg/s] (쪽 2 음수 = B2 입구), T [K], RH, stop [s], nuri_ma (빈 값이면 참), sig (냉각탑 PS 입력),
% over (base 필드를 바꾸는 구조체, 예: 습공기 포트 방식의 med).
simscape_lib_fluid_systems_508c_setup;
E = 'fluids.heat_exchangers.enum.';
P0 = 0.101325;
rows = {};
if strcmp(kind, 'HX')
    blk = 'Thermal Liquid - Moist Air/Heat Exchanger (TL-MA)';
    base = struct('blk', blk, 'med', {{'TL', 'MA'}}, 'params', {{}}, 'm', [0.3 -0.3], 'T', [333.15 293.15], 'p', [P0 P0], ...
        'dp', [0.01 0.001], 'RH', [0 0.5], 'stop', 600, 'nuri_ma', true, 'out_source', [false false]);
    % 정지 시간: TL 쪽 관 25개 (지름 0.05 m, 길이 1 m)의 물 약 49 kg. 체류 시간의 25배, 최소 600 s.
    stopf = @(m) max(600, 25 * 49 / abs(m(1)));
    m0 = [0.3 -0.3];
    T0 = [333.15 293.15];
    H0 = [0 0.5];
    add = @(tag, prm, m, T, H) {tag, prm, m, T, H, stopf(m), [], [], []};
    rows(end+1, :) = add('nominal', {}, m0, T0, H0);
    for k = [0.3 0.5 2 3]
        rows(end+1, :) = add(sprintf('m1x%g', k), {}, [0.3 * k -0.3], T0, H0); %#ok<*SAGROW>
    end
    for k = [0.3 0.5 2 3]
        rows(end+1, :) = add(sprintf('m2x%g', k), {}, [0.3 -0.3 * k], T0, H0);
    end
    rows(end+1, :) = add('T1in=353', {}, m0, [353.15 293.15], H0);
    rows(end+1, :) = add('T2in=303', {}, m0, [333.15 303.15], H0);
    rows(end+1, :) = add('RH2=0', {}, m0, T0, [0 0]);
    rows(end+1, :) = add('RH2=0.9', {}, m0, T0, [0 0.9]);
    rows(end+1, :) = add('reverse_m1<0', {}, [-0.3 -0.3], T0, H0);
    rows(end+1, :) = add('reverse_m2>0', {}, [0.3 0.3], T0, H0);
    % 응결: TL 쪽이 차갑고 MA 쪽이 덥고 습하다.
    Tc = [283.15 313.15];
    rows(end+1, :) = add('cond_RH2=0.9', {}, m0, Tc, [0 0.9]);
    rows(end+1, :) = add('cond_RH2=0.5', {}, m0, Tc, [0 0.5]);
    rows(end+1, :) = add('cond_RH2=0.9_m2x0.3', {}, [0.3 -0.09], Tc, [0 0.9]);
    rows(end+1, :) = add('cond_RH2=0.9_m1x3', {}, [0.9 -0.3], Tc, [0 0.9]);
    rows(end+1, :) = add('cond_fraction_entrained=0.5', {'fraction_entrained_MA', '0.5'}, m0, Tc, [0 0.9]);
    rows(end+1, :) = add('cond_RH_ws=0.9', {'RH_ws_MA', '0.9'}, m0, Tc, [0 0.9]);
    % 흐름 배치와 교차류 혼합 방식
    rows(end+1, :) = add('parallel', {'flow_arrangement', [E 'FlowArrangementTLMA.Parallel']}, m0, T0, H0);
    rows(end+1, :) = add('counter', {'flow_arrangement', [E 'FlowArrangementTLMA.Counter']}, m0, T0, H0);
    mix = {'MixedMixed', 'UnmixedUnmixed', 'MixedUnmixed', 'UnmixedMixed'};
    for i = 1:numel(mix)
        rows(end+1, :) = add(['cross_' mix{i}], {'cross_flow_arrangement', [E 'CrossFlowArrangementTLMA.' mix{i}]}, m0, T0, H0);
    end
    % 열전달 계수와 압력 손실 방식
    rows(end+1, :) = add('TL_tube_colburn', {'tube_heat_coeff_spec_TL', [E 'TubeHeatCoeffSpec.Colburn']}, m0, T0, H0);
    rows(end+1, :) = add('TL_tube_colburn_m1x3', {'tube_heat_coeff_spec_TL', [E 'TubeHeatCoeffSpec.Colburn']}, [0.9 -0.3], T0, H0);
    rows(end+1, :) = add('TL_tube_losscoeff', {'tube_pressure_loss_spec_TL', [E 'TubePressureLossSpec.LossCoeff']}, m0, T0, H0);
    rows(end+1, :) = add('TL_local_losscoeff', {'tube_local_pressure_loss_spec_TL', [E 'LocalLossSpec.LossCoefficient']}, m0, T0, H0);
    rows(end+1, :) = add('MA_bank_staggered', {'bank_arrangement_MA', [E 'BankArrangement.Staggered']}, m0, T0, H0);
    rows(end+1, :) = add('MA_bank_colburn', {'bank_heat_coeff_spec_MA', [E 'BankHeatCoeffSpec.Colburn']}, m0, T0, H0);
    rows(end+1, :) = add('MA_bank_euler', {'bank_pressure_loss_spec_MA', [E 'BankPressureLossSpec.Euler']}, m0, T0, H0);
    % 유로 형상
    rows(end+1, :) = add('TL_geometry_bank', {'flow_geometry_TL', [E 'FlowGeometryTL.AcrossTubeBank']}, m0, T0, H0);
    rows(end+1, :) = add('TL_geometry_generic', {'flow_geometry_TL', [E 'FlowGeometryTL.Generic']}, m0, T0, H0);
    rows(end+1, :) = add('MA_geometry_tubes', {'flow_geometry_MA', [E 'FlowGeometryMA.InsideTubes']}, m0, T0, H0);
    rows(end+1, :) = add('MA_geometry_generic', {'flow_geometry_MA', [E 'FlowGeometryMA.Generic']}, m0, T0, H0);
    % 벽, 오염, 핀
    rows(end+1, :) = add('fouling=0', {'fouling_factor_TL', '0', 'fouling_factor_MA', '0'}, m0, T0, H0);
    rows(end+1, :) = add('R_wall=1e-3', {'R_wall', '1e-3'}, m0, T0, H0);
    rows(end+1, :) = add('fin_area_MA=2', {'fin_area_MA', '2'}, m0, T0, H0);
    rows(end+1, :) = add('fin_area_MA=2_eff=0.9', {'fin_area_MA', '2', 'fin_efficiency_MA', '0.9'}, m0, T0, H0);
    rows(end+1, :) = add('wall_thermal_mass', {'wall_thermal_mass', 'true'}, m0, T0, H0);
    % Simscape 기본 습공기 표 (비교용)
    rows(end+1, :) = {'simscape_default_table_nominal', {}, m0, T0, H0, stopf(m0), false, [], []};
    rows(end+1, :) = {'simscape_default_table_cond', {}, m0, Tc, [0 0.9], stopf(m0), false, [], []};
    out = 'r508d_hx_tlma.csv';
else
    blk = 'Thermal Liquid - Moist Air/Cooling Tower (TL-MA)';
    % 냉각탑 기본값: 물 42.7 kg/s, 입구 35 °C. 공기 30 m^3/s, 34.28 °C, 습구 25.56 °C (InputSignals 방식).
    % PS 입력 순서 (단위 오류 메시지로 확인): R1 공기 유량, R2 압력, R3 온도, R4 습도 (기본은 습구 온도).
    base = struct('blk', blk, 'med', {{'TL', 'SIG'}}, 'params', {{}}, 'm', [42.7 0], 'T', [308.15 307.43], 'p', [P0 P0], ...
        'dp', [0 0], 'RH', [0 0.5], 'stop', 3000, 'nuri_ma', true, 'out_source', [true false]);
    m0 = [42.7 0];
    T0 = [308.15 307.43];
    st = 3000;
    sig = @(q, T, Tw) {q, 'm^3/s'; 101325, 'Pa'; T, 'K'; Tw, 'K'};
    S0 = sig(30, 307.43, 298.71);
    add = @(tag, prm, m, T, S) {tag, prm, m, T, [0 0], st, [], S, []};
    rows(end+1, :) = add('nominal', {}, m0, T0, S0);
    for k = [0.3 0.5 2 3]
        rows(end+1, :) = add(sprintf('m1x%g', k), {}, [42.7 * k 0], T0, S0);
    end
    for k = [0.3 0.5 2 3]
        rows(end+1, :) = add(sprintf('qair_x%g', k), {}, m0, T0, sig(30 * k, 307.43, 298.71));
    end
    rows(end+1, :) = add('T1in=313.15', {}, m0, [313.15 307.43], S0);
    rows(end+1, :) = add('T1in=303.15', {}, m0, [303.15 307.43], S0);
    rows(end+1, :) = add('Tair=300_Tw=290', {}, m0, T0, sig(30, 300, 290));
    rows(end+1, :) = add('Tw=303', {}, m0, T0, sig(30, 307.43, 303));
    % 상대 습도 입력 (R4 단위 1)
    rh = {'humidity_spec_MA', 'foundation.enum.HumiditySpec.RelativeHumidity'};
    for h = [0 0.5 0.9]
        rows(end+1, :) = add(sprintf('RH=%g', h), rh, m0, T0, {30, 'm^3/s'; 101325, 'Pa'; 307.43, 'K'; h, '1'});
    end
    % 응결: 물이 차갑고 공기가 덥고 습하다.
    % 공기 313 K, RH 0.9 행 3개는 R2026a에서 끝나지 않는다 (물 288 K: t = 2.25e-4 s에 스텝이 1e-18 s까지 줄어든다.
    % 물 303 K, 295 K: 7분 안에 끝나지 않았다). 실행할 때 skip_tags로 뺀다.
    rows(end+1, :) = add('cond_T1=288_air313_RH0.9', rh, m0, [288.15 313.15], {30, 'm^3/s'; 101325, 'Pa'; 313.15, 'K'; 0.9, '1'});
    rows(end+1, :) = add('cond_T1=303_air313_RH0.9', rh, m0, [303.15 313.15], {30, 'm^3/s'; 101325, 'Pa'; 313.15, 'K'; 0.9, '1'});
    rows(end+1, :) = add('cond_T1=295_air313_RH0.9', rh, m0, [295.15 313.15], {30, 'm^3/s'; 101325, 'Pa'; 313.15, 'K'; 0.9, '1'});
    rows(end+1, :) = add('reverse_m1<0', {}, [-42.7 0], T0, S0);
    rows(end+1, :) = add('cross', {'flow_arrangement', [E 'CoolingTowerFlowArrangement.Cross']}, m0, T0, S0);
    % 명목 용량 지정 방식
    rows(end+1, :) = add('capacity_MassFlow', {'capacity_spec_nominal_TL', [E 'CoolingTowerCapacitySpecTL.MassFlow']}, m0, T0, S0);
    rows(end+1, :) = add('capacity_CoolingTower', {'capacity_spec_nominal_TL', [E 'CoolingTowerCapacitySpecTL.CoolingTower']}, m0, T0, S0);
    rows(end+1, :) = add('capacity_CoolingEvaporator', {'capacity_spec_nominal_TL', [E 'CoolingTowerCapacitySpecTL.CoolingEvaporator']}, m0, T0, S0);
    rows(end+1, :) = add('q_nominal_TL=200', {'q_nominal_TL', '200'}, m0, T0, S0);
    rows(end+1, :) = add('T_out_nominal_TL=31', {'T_out_nominal_TL', '31'}, m0, T0, S0);
    % 공기 유량 지정 방식
    rows(end+1, :) = add('air_MassFlow', {'flow_rate_spec_MA', [E 'CoolingTowerFlowRateSpecMA.MassFlow']}, m0, T0, {34.1, 'kg/s'; 101325, 'Pa'; 307.43, 'K'; 298.71, 'K'});
    rows(end+1, :) = add('air_FanPower', {'flow_rate_spec_MA', [E 'CoolingTowerFlowRateSpecMA.FanPower']}, m0, T0, {7.5, 'kW'; 101325, 'Pa'; 307.43, 'K'; 298.71, 'K'});
    rows(end+1, :) = add('output_power', {'output_power_MA', 'true'}, m0, T0, S0);
    rows(end+1, :) = add('full_nominal_condition', {'full_nominal_condition_MA', 'true'}, m0, T0, S0);
    rows(end+1, :) = add('RH_ws=0.9', {'RH_ws_MA', '0.9'}, m0, T0, S0);
    % 수조, 보충수, 비산
    % 수조가 없으면 출구 유량원과 입구 유량원이 같은 유량을 두 번 정한다. 출구는 저장조에 바로 잇는다.
    rows(end+1, :) = {'basin_off', {'basin_model_TL', 'false'}, m0, T0, [0 0], st, [], S0, struct('out_source', [false false])};
    rows(end+1, :) = add('T_makeup=25', {'T_makeup_TL', '25'}, m0, T0, S0);
    rows(end+1, :) = add('drift_rate=0.002', {'drift_rate_TL', '0.002'}, m0, T0, S0);
    % 자동 보충을 끄면 R5 (보충수 체적 유량, m^3/s)와 R6 (보충수 온도, K) 입력과 R7 출력이 생긴다.
    Sm = [S0; {0, 'm^3/s'; 288.15, 'K'}];
    rows(end+1, :) = {'auto_replenish_off_makeup0_600s', {'auto_replenish_TL', 'false'}, m0, T0, [0 0], 600, [], Sm, []};
    Sm1 = [S0; {1e-3, 'm^3/s'; 288.15, 'K'}];
    rows(end+1, :) = {'auto_replenish_off_makeup1L_600s', {'auto_replenish_TL', 'false'}, m0, T0, [0 0], 600, [], Sm1, []};
    % 습공기 포트 방식: 쪽 2가 R1 (A2), R2 (B2) 습공기 포트가 된다. 공기 34.1 kg/s, 34.28 °C, 상대 습도 0.5.
    mp = {'operating_conditions_MA', [E 'CoolingTowerOperatingConditionsMA.MoistAirPorts']};
    for k = [1 0.5]
        r = {sprintf('MA_ports_mair_x%g', k), mp, [42.7 -34.1 * k], T0, [0 0.5], st, [], [], struct('med', {{'TL', 'MA'}}, 'dp', [0 0.001])};
        rows(end+1, :) = r;
    end
    out = 'r508d_cooling_tower.csv';
    if exist('ct_nuri', 'var') && ct_nuri
        % InputSignals 방식의 블록 안 습공기는 Simscape 기본 표를 쓰고, 연결 없는 Moist Air Properties 블록은 반영되지 않는다.
        % 그래서 같은 조건을 MoistAirPorts 방식으로 다시 돌린다: 공기 질량 유량은 InputSignals 행의 simlog 값,
        % 입구 습도는 같은 습구 온도 (또는 같은 RH), 출구 저장조는 입구보다 250 Pa 낮다.
        % 각 행을 Nuri 표와 Simscape 기본 표로 한 번씩 돌려 표 차이와 방식 차이를 나눈다.
        % 열: tag, m1 [kg/s], 공기 질량 유량 [kg/s], 공기 T [K], 습구 T [K] (NaN이면 RH 사용), RH
        cn = {
            'nominal',          42.7,  34.1002422545,  307.43, 298.71, 0
            'qair_x0.3',        42.7,  10.2300726763,  307.43, 298.71, 0
            'qair_x3',          42.7,  102.300726763,  307.43, 298.71, 0
            'm1x0.3',           12.81, 34.1002422545,  307.43, 298.71, 0
            'm1x3',             128.1, 34.1002422545,  307.43, 298.71, 0
            'RH=0',             42.7,  34.4459851287,  307.43, NaN,    0
            'RH=0.9',           42.7,  33.8235119386,  307.43, NaN,    0.9
            'Tair=300_Tw=290',  42.7,  35.1338011806,  300,    290,    0
        };
        % 저장조 미량 기체 질량 분율은 0으로 둔다 (6e-4로 바꿔도 결과가 비트 단위로 같았다).
        rows = {};
        tabname = {'nuri', 'simscape_default'};
        tabflag = [true false];
        for j = 1:2
            for i = 1:size(cn, 1)
                ov = struct('med', {{'TL', 'MA'}}, 'dp', [0 0.00025], 'Tw', [NaN cn{i, 5}], 'x_g', 0);
                tag = sprintf('%s_maports_%s', cn{i, 1}, tabname{j});
                rows(end+1, :) = {tag, mp, [cn{i, 2} -cn{i, 3}], [308.15 cn{i, 4}], [0 cn{i, 6}], st, tabflag(j), [], ov};
            end
        end
        out = 'r508d_cooling_tower_nuri.csv';
    end
end
% 선택: skip_tags (셀 배열)에 있는 행을 뺀다. 오래 멈추는 행을 따로 돌릴 때 쓴다.
if exist('skip_tags', 'var')
    keep = ~ismember(rows(:, 1), skip_tags);
    rows = rows(keep, :);
end
if exist('only_tags', 'var')
    keep = ismember(rows(:, 1), only_tags);
    rows = rows(keep, :);
    out = strrep(out, '.csv', '_only.csv');
end
simscape_lib_fluid_systems_508d_batch(base, rows, out);
