% 508e-1: System-Level Heat Exchanger (2P-2P)와 System-Level Condenser Evaporator (2P-G), (2P-MA), (2P-TL) 탐침 행.
% 변수 kind ('2P2P', '2PG', '2PMA', '2PTL')를 먼저 정한다. 쪽 1 = 2P (L1 A1, L2 B1), 쪽 2 = R1 (A2), R2 (B2).
% 쪽 2 유량이 음수면 B2가 입구다 (기본 대향류 배치에 맞춘 방향).
% 행: tag, params, m [kg/s], T [K] (2P가 아닌 쪽 입구 온도), RH, stop [s], nuri_ma, e2p ({쪽1, 쪽2}), over.
% 2P 저장조 상태는 c.e2p{쪽} = {방식, 값}이고, 압력은 over.p로 바꾼다 (MPa).
simscape_lib_fluid_systems_508e_setup;
E = 'fluids.heat_exchangers.enum.';
P0 = 0.101325;
rows = {};
m2p = 0.001;
stopf = @(m) max(600, 30 * 0.05 / abs(m(1)));
switch kind
    case '2P2P'
        blk = 'Two-Phase Fluid/System-Level Heat Exchanger (2P-2P)';
        med = {'2P', '2P'};
        p0 = [1 0.1];
        dp = [0.001 0.001];
        m0 = [m2p -m2p];
        T0 = [300 300];
        H0 = [0 0];
        e0 = {{'Enthalpy', 440}, {'Enthalpy', 230}};
        s1 = '2P1';
        oc = [E 'SystemLevelOperatingCondition2P2P.'];
        fa = [E 'SystemLevelFlowArrangement2P2P.'];
        out = 'r508e_sl_2p2p.csv';
    otherwise
        x = kind(3:end);
        names = struct('G', 'Gas', 'MA', 'Moist Air', 'TL', 'Thermal Liquid');
        blk = sprintf('Two-Phase Fluid - %s/System-Level Condenser Evaporator (2P-%s)', names.(x), x);
        med = {'2P', x};
        if strcmp(x, 'TL')
            dp = [0.001 0.01];
        else
            dp = [0.001 0.001];
        end
        p0 = [1 P0];
        m0 = [m2p -0.1];
        T0 = [300 293.15];
        H0 = [0 0.5];
        e0 = {{'Enthalpy', 440}, {}};
        s1 = '2P';
        oc = [E 'SystemLevelOperatingCondition2P' x '.'];
        fa = [E 'SystemLevelFlowArrangement2P' x '.'];
        out = ['r508e_sl_2p' lower(x) '.csv'];
end
base = struct('blk', blk, 'med', {med}, 'params', {{}}, 'm', m0, 'T', T0, 'p', p0, 'dp', dp, 'RH', H0, 'stop', 600, 'nuri_ma', true);
base.e2p = e0;
add = @(tag, prm, m, T, H, e, ov) {tag, prm, m, T, H, stopf(m), [], e, ov};
% 명목 (응축 쪽 1: 1 MPa, 440 kJ/kg 과열 증기)
rows(end+1, :) = add('nominal', {}, m0, T0, H0, e0, []);
for k = [0.1 0.3 0.5 2]
    rows(end+1, :) = add(sprintf('m1x%g', k), {}, [m0(1) * k m0(2)], T0, H0, e0, []); %#ok<*SAGROW>
end
for k = [0.1 0.3 0.5 2]
    rows(end+1, :) = add(sprintf('m2x%g', k), {}, [m0(1) m0(2) * k], T0, H0, e0, []);
end
% 쪽 1 입구 상태 (1 MPa): 과냉 액 5 K, 건도 0.1, 0.5, 과열 10 K
st1 = {'sub5K', {'Subcooling', 5}; 'x0.1', {'Quality', 0.1}; 'x0.5', {'Quality', 0.5}; 'sup10K', {'Superheating', 10}};
for i = 1:size(st1, 1)
    rows(end+1, :) = add(['in1_' st1{i, 1}], {}, m0, T0, H0, {st1{i, 2}, e0{2}}, []);
end
if strcmp(kind, '2P2P')
    % 쪽 2 입구 상태 (0.1 MPa)
    st2 = {'x0.1', {'Quality', 0.1}; 'x0.5', {'Quality', 0.5}; 'sup5K', {'Superheating', 5}; 'sub5K', {'Subcooling', 5}};
    for i = 1:size(st2, 1)
        rows(end+1, :) = add(['in2_' st2{i, 1}], {}, m0, T0, H0, {e0{1}, st2{i, 2}}, []);
    end
    % 운전 방향을 바꿈: 쪽 1이 차가운 증발 쪽 (0.1 MPa, 230 kJ/kg), 쪽 2가 뜨거운 응축 쪽 (1 MPa, 440 kJ/kg).
    heat = {['operating_condition_' s1], [oc 'Heating'], 'p_in_nominal_2P1', '0.1', 'h_in_nominal_2P1', '230', 'p_in_nominal_2P2', '1', 'h_in_nominal_2P2', '440'};
    ov = struct('p', [0.1 1]);
    rows(end+1, :) = add('heating_side1', heat, m0, T0, H0, {{'Enthalpy', 230}, {'Enthalpy', 440}}, ov);
    rows(end+1, :) = add('heating_side1_m1x2', heat, [2 * m0(1) m0(2)], T0, H0, {{'Enthalpy', 230}, {'Enthalpy', 440}}, ov);
    rows(end+1, :) = add('heating_side1_in1_x0.1', heat, m0, T0, H0, {{'Quality', 0.1}, {'Enthalpy', 440}}, ov);
    % 명목 지정 방식
    rows(end+1, :) = add('capacity_outlet_h250', {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('capacity_outlet_sub5K', {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition'], ...
        'outlet_spec_cool_2P1', [E 'SystemLevelOutletSpecCondenser2P.Subcooling']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('capacity_outlet_x0', {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition'], ...
        'outlet_spec_cool_2P1', [E 'SystemLevelOutletSpecCondenser2P.Quality']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('pressure_spec_Tsat', {'pressure_spec_2P1', [E 'SystemLevelPressureSpec2P.SaturationTemperature'], ...
        'pressure_spec_2P2', [E 'SystemLevelPressureSpec2P.SaturationTemperature']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('inlet_spec_quality', {'inlet_spec_2P1', [E 'SystemLevelInletSpec2P.Quality'], 'inlet_spec_2P2', [E 'SystemLevelInletSpec2P.Quality']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('inlet_spec_temperature', {'inlet_spec_2P1', [E 'SystemLevelInletSpec2P.Temperature']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('Q_nominal=0.2', {'Q_nominal', '0.2'}, m0, T0, H0, e0, []);
else
    % 쪽 2 입구 온도
    rows(end+1, :) = add('T2in=303', {}, m0, [300 303.15], H0, e0, []);
    rows(end+1, :) = add('T2in=283', {}, m0, [300 283.15], H0, e0, []);
    % 증발기 운전: 쪽 1 0.3 MPa, 250 kJ/kg (2상), 쪽 2 293.15 K.
    evap = {['operating_condition_' s1], [oc 'Evaporator'], 'p_in_nominal_2P', '0.3', 'h_in_nominal_2P', '250'};
    ov = struct('p', [0.3 P0]);
    ee = {{'Enthalpy', 250}, {}};
    rows(end+1, :) = add('evap_nominal', evap, m0, T0, H0, ee, ov);
    rows(end+1, :) = add('evap_m1x0.5', evap, [0.5 * m0(1) m0(2)], T0, H0, ee, ov);
    rows(end+1, :) = add('evap_m1x2', evap, [2 * m0(1) m0(2)], T0, H0, ee, ov);
    rows(end+1, :) = add('evap_m2x0.3', evap, [m0(1) 0.3 * m0(2)], T0, H0, ee, ov);
    rows(end+1, :) = add('evap_in1_x0.1', evap, m0, T0, H0, {{'Quality', 0.1}, {}}, ov);
    rows(end+1, :) = add('evap_in1_x0.5', evap, m0, T0, H0, {{'Quality', 0.5}, {}}, ov);
    rows(end+1, :) = add('evap_capacity_outlet_sup5K', [evap, {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition'], ...
        'outlet_spec_evap_2P', [E 'SystemLevelOutletSpecEvaporator2P.Superheating']}], m0, T0, H0, ee, ov);
    rows(end+1, :) = add('evap_pressure_spec_Tevap', [evap, {'pressure_spec_evap_2P', [E 'SystemLevelPressureSpecEvaporator2P.EvaporatingTemperature'], 'T_evap_nominal_2P', '273.15'}], m0, T0, H0, ee, ov);
    if strcmp(x, 'MA')
        rows(end+1, :) = add('RH2=0', {}, m0, T0, [0 0], e0, []);
        rows(end+1, :) = add('RH2=0.9', {}, m0, T0, [0 0.9], e0, []);
        rows(end+1, :) = add('evap_RH2=0.9_cond', evap, m0, T0, [0 0.9], ee, ov);
        rows(end+1, :) = add('evap_RH2=0.9_T2=303', evap, m0, [300 303.15], [0 0.9], ee, ov);
        rows(end+1, :) = add('evap_RH2=0.9_fraction_entrained=0.5', [evap, {'fraction_entrained_MA', '0.5'}], m0, T0, [0 0.9], ee, ov);
        rows(end+1, :) = add('evap_RH2=0.9_RH_ws=0.9', [evap, {'RH_ws_MA', '0.9'}], m0, T0, [0 0.9], ee, ov);
        rows(end+1, :) = {'simscape_default_table_nominal', {}, m0, T0, H0, stopf(m0), false, e0, []};
    end
    % 명목 지정 방식 (응축기)
    rows(end+1, :) = add('capacity_outlet_h250', {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('capacity_outlet_sub5K', {['capacity_spec_' s1], [E 'SystemLevelCapacitySpec.OutletCondition'], ...
        'outlet_spec_cond_2P', [E 'SystemLevelOutletSpecCondenser2P.Subcooling']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('pressure_spec_Tcond', {'pressure_spec_cond_2P', [E 'SystemLevelPressureSpecCondenser2P.CondensingTemperature']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('inlet_spec_quality', {'inlet_spec_2P', [E 'SystemLevelInletSpec2P.Quality']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('inlet_spec_temperature', {'inlet_spec_2P', [E 'SystemLevelInletSpec2P.Temperature']}, m0, T0, H0, e0, []);
    rows(end+1, :) = add('Q_nominal=0.2', {'Q_nominal', '0.2'}, m0, T0, H0, e0, []);
end
% 유량 방향 바꿈과 흐름 배치
rows(end+1, :) = add('reverse_m1<0', {}, [-m0(1) m0(2)], T0, H0, e0, []);
rows(end+1, :) = add('reverse_m2>0', {}, [m0(1) -m0(2)], T0, H0, e0, []);
rows(end+1, :) = add('parallel', {'flow_arrangement', [fa 'Parallel']}, m0, T0, H0, e0, []);
rows(end+1, :) = add('cross', {'flow_arrangement', [fa 'Cross']}, m0, T0, H0, e0, []);
rows(end+1, :) = add('wall_thermal_mass', {'wall_thermal_mass', 'true'}, m0, T0, H0, e0, []);
% 선택: small_area [m^2]가 있으면 2P 쪽 블록 포트 면적과 2P 저장조·유량원 면적을 모두 그 값으로 둔다
% (포트 대류의 역류 섞임을 줄여 구간 식만 보기 위한 탐침). 2P-2P는 Q_nominal 0.05, 0.1, 0.3, 0.4 kW 행을 더한다.
if exist('small_area', 'var')
    a = num2str(small_area, 17);
    if strcmp(kind, '2P2P')
        area_prm = {'area_A1', a, 'area_B1', a, 'area_A2', a, 'area_B2', a};
        for q = {'0.05', '0.1', '0.3', '0.4'}
            rows(end+1, :) = add(['Q_nominal=' q{1}], {'Q_nominal', q{1}}, m0, T0, H0, e0, []);
        end
    else
        area_prm = {'area_A1', a, 'area_B1', a};
    end
    for k = 1:size(rows, 1)
        rows{k, 2} = [area_prm, rows{k, 2}];
    end
    base.area2p = small_area;
    out = strrep(out, '.csv', '_smallport.csv');
end
% 선택: skip_tags에 있는 행은 뺀다 (멈추는 행). only_tags가 있으면 그 행만 돌린다.
if exist('keep_regex', 'var')
    % 선택: 태그가 정규식 keep_regex에 맞는 행만 남긴다.
    rows = rows(~cellfun(@isempty, regexp(rows(:, 1), keep_regex, 'once')), :);
end
if exist('skip_tags', 'var')
    rows = rows(~ismember(rows(:, 1), skip_tags), :);
end
if exist('only_tags', 'var')
    rows = rows(ismember(rows(:, 1), only_tags), :);
    out = strrep(out, '.csv', '_only.csv');
end
% 선택: stop_scale이 있으면 모든 행의 끝 시간을 그 배수로 늘린다 (정상 상태에 늦게 닿는 행의 재실행).
if exist('stop_scale', 'var')
    rows(:, 6) = num2cell(cell2mat(rows(:, 6)) * stop_scale);
    out = strrep(out, '.csv', sprintf('_stop%g.csv', stop_scale));
end
simscape_lib_fluid_systems_508e_batch(base, rows, out);
