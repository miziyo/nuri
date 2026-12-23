% 508e-2: Condenser Evaporator (2P-G), (2P-MA), (TL-2P)와 Plate Condenser Evaporator (TL-2P) 탐침 행.
% 변수 kind ('CE2PG', 'CE2PMA', 'CETL2P', 'PLATE')를 먼저 정한다.
% 2P 쪽: R-134a (Nuri 표). 응축 명목 1 MPa, 440 kJ/kg (과열 증기), 0.1 kg/s (관 25개, 관마다 Re 약 8000).
%   증발 운전 0.3 MPa, 250 kJ/kg (2상), 0.1 kg/s. m2p 변수가 있으면 그 유량을 쓴다. 블록 초기 상태도 같은 압력과 엔탈피로 둔다.
% 다른 쪽: 공기 (G, MA RH 0.5) 0.5 kg/s 또는 물 (TL) 0.5 kg/s, 0.101325 MPa, 293.15 K.
% 2P 쪽 출구 저장조는 0.001 MPa 낮다 (유량원이 유량을 정하므로 블록 압력 강하는 결과로 나온다).
% 행 형식은 simscape_lib_fluid_systems_508e_batch를 따른다.
simscape_lib_fluid_systems_508e_setup;
E = 'fluids.heat_exchangers.enum.';
P0 = 0.101325;
switch kind
    case 'CE2PG'
        blk = 'Two-Phase Fluid - Gas/Condenser Evaporator (2P-G)';
        med = {'2P', 'G'};
        fa = [E 'FlowArrangement2PG.'];
        cfa = [E 'CrossFlowArrangement2PG.'];
        other = 'G';
        out = 'r508e_ce_2pg.csv';
    case 'CE2PMA'
        blk = 'Two-Phase Fluid - Moist Air/Condenser Evaporator (2P-MA)';
        med = {'2P', 'MA'};
        fa = [E 'FlowArrangement2PMA.'];
        cfa = [E 'CrossFlowArrangement2PMA.'];
        other = 'MA';
        out = 'r508e_ce_2pma.csv';
    case 'CETL2P'
        blk = 'Two-Phase Fluid - Thermal Liquid/Condenser Evaporator (TL-2P)';
        med = {'TL', '2P'};
        fa = [E 'FlowArrangementTL2P.'];
        cfa = [E 'CrossFlowArrangementTL2P.'];
        other = 'TL';
        out = 'r508e_ce_tl2p.csv';
    case 'PLATE'
        blk = 'Two-Phase Fluid - Thermal Liquid/Plate Condenser Evaporator (TL-2P)';
        med = {'TL', '2P'};
        fa = [E 'PlateFlowArrangement.'];
        cfa = '';
        other = 'TL';
        out = 'r508e_plate_tl2p.csv';
end
i2 = find(strcmp(med, '2P'));
io = 3 - i2;
if ~exist('m2p', 'var')
    m2p = 0.1;
end
mo = 0.5;
p = zeros(1, 2); p(i2) = 1; p(io) = P0;
dp = [0.001 0.001];
m0 = zeros(1, 2); m0(i2) = m2p; m0(io) = mo;
if strcmp(kind, 'CE2PMA')
    % 공기가 A2 (R1)로 들어가면 기본 상관식 (관 다발 Martin 압력 손실)에서 t = 0에 B2 온도 어설션이 난다.
    % (Euler 압력 손실이나 B2 입구 방향은 된다.) 그래서 이 블록은 공기를 B2 (R3)로 넣는다.
    m0(io) = -mo;
end
T0 = [293.15 293.15];
H0 = [0 0];
if strcmp(other, 'MA')
    H0(io) = 0.5;
end
e0 = {{}, {}}; e0{i2} = {'Enthalpy', 440};
init_cond = {'energy_spec_2P', 'foundation.enum.energy_spec.enthalpy', 'p_init_2P', '1', 'h_init_2P', '440'};
init_evap = {'energy_spec_2P', 'foundation.enum.energy_spec.enthalpy', 'p_init_2P', '0.3', 'h_init_2P', '250'};
base = struct('blk', blk, 'med', {med}, 'params', {{}}, 'm', m0, 'T', T0, 'p', p, 'dp', dp, 'RH', H0, 'stop', 3000, 'nuri_ma', true);
base.e2p = e0;
if strcmp(kind, 'CE2PMA')
    base.portA = {'L1', 'R1'};
    base.portB = {'L3', 'R3'};
    % RelTol 1e-9, AbsTol 1e-10에서는 냉매 0.1 kg/s 명목 행이 t 약 1.6e-7 s에 최소 걸음에 걸려 멈춘다.
    % RelTol 1e-7, AbsTol 1e-9로 풀고, 같은 행의 1e-6/1e-8 결과와 열 흐름이 9자리까지 같음을 확인했다.
    base.tol = [1e-7 1e-9];
end
% 선택: tol_set = [RelTol AbsTol]이 있으면 모든 행에 쓴다.
if exist('tol_set', 'var')
    base.tol = tol_set;
end
pe = p; pe(i2) = 0.3;
ovE = struct('p', pe);
ee = e0; ee{i2} = {'Enthalpy', 250};
rows = {};
add = @(tag, prm, m, T, H, e, ov) {tag, prm, m, T, H, 3000, [], e, ov};
scale = @(k, side) m0 .* (1 + (k - 1) * ((1:2) == side));
with2 = @(st) setcell(e0, i2, st);
rows(end+1, :) = add('nominal', init_cond, m0, T0, H0, e0, []);
for k = [0.1 0.3 0.5 2]
    rows(end+1, :) = add(sprintf('m2Px%g', k), init_cond, scale(k, i2), T0, H0, e0, []); %#ok<*SAGROW>
end
for k = [0.1 0.3 0.5 2]
    rows(end+1, :) = add(sprintf('m%sx%g', other, k), init_cond, scale(k, io), T0, H0, e0, []);
end
st = {'sub5K', {'Subcooling', 5}; 'x0.1', {'Quality', 0.1}; 'x0.5', {'Quality', 0.5}; 'sup10K', {'Superheating', 10}};
for i = 1:size(st, 1)
    rows(end+1, :) = add(['in2P_' st{i, 1}], init_cond, m0, T0, H0, setcell(e0, i2, st{i, 2}), []);
end
Tw = T0; Tw(io) = 303.15;
rows(end+1, :) = add(['T' other '=303.15'], init_cond, m0, Tw, H0, e0, []);
Tc = T0; Tc(io) = 283.15;
rows(end+1, :) = add(['T' other '=283.15'], init_cond, m0, Tc, H0, e0, []);
% 증발 운전 (0.3 MPa, 포화 약 274 K)
rows(end+1, :) = add('evap_nominal', init_evap, m0, T0, H0, ee, ovE);
rows(end+1, :) = add('evap_m2Px0.5', init_evap, scale(0.5, i2), T0, H0, ee, ovE);
rows(end+1, :) = add('evap_m2Px2', init_evap, scale(2, i2), T0, H0, ee, ovE);
rows(end+1, :) = add(sprintf('evap_m%sx0.3', other), init_evap, scale(0.3, io), T0, H0, ee, ovE);
rows(end+1, :) = add('evap_in2P_x0.1', init_evap, m0, T0, H0, setcell(e0, i2, {'Quality', 0.1}), ovE);
rows(end+1, :) = add('evap_in2P_x0.5', init_evap, m0, T0, H0, setcell(e0, i2, {'Quality', 0.5}), ovE);
rows(end+1, :) = add('evap_in2P_sub5K', init_evap, m0, T0, H0, setcell(e0, i2, {'Subcooling', 5}), ovE);
if strcmp(other, 'MA')
    Hh = H0; Hh(io) = 0.9;
    rows(end+1, :) = add('evap_RH=0.9', init_evap, m0, T0, Hh, ee, ovE);
    rows(end+1, :) = add('evap_RH=0.9_T=303.15', init_evap, m0, Tw, Hh, ee, ovE);
    rows(end+1, :) = add('RH=0', init_cond, m0, T0, [0 0], e0, []);
    rows(end+1, :) = {'simscape_default_table_nominal', init_cond, m0, T0, H0, 3000, false, e0, []};
end
% 유량 방향 바꿈
rows(end+1, :) = add('reverse_2P', init_cond, m0 .* (1 - 2 * ((1:2) == i2)), T0, H0, e0, []);
rows(end+1, :) = add(['reverse_' other], init_cond, m0 .* (1 - 2 * ((1:2) == io)), T0, H0, e0, []);
% 흐름 배치와 상관식 선택
if strcmp(kind, 'PLATE')
    rows(end+1, :) = add('parallel', [init_cond, {'flow_arrangement', [fa 'Parallel']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('evap_parallel', [init_evap, {'flow_arrangement', [fa 'Parallel']}], m0, T0, H0, ee, ovE);
    rows(end+1, :) = add('chevron', [init_cond, {'plate_corrugation_spec', [E 'PlateCorrugationSpec.ChevronGeometry']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('colburn_both', [init_cond, {'plate_heat_coeff_spec_TL', [E 'PlateHeatCoeffSpec.Colburn'], 'plate_heat_coeff_spec_2P', [E 'PlateHeatCoeffSpec2P.Colburn']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('evap_colburn_both', [init_evap, {'plate_heat_coeff_spec_TL', [E 'PlateHeatCoeffSpec.Colburn'], 'plate_heat_coeff_spec_2P', [E 'PlateHeatCoeffSpec2P.Colburn']}], m0, T0, H0, ee, ovE);
    rows(end+1, :) = add('friction_factor_both', [init_cond, {'plate_pressure_loss_spec_TL', [E 'PlatePressureLossSpec.FrictionFactor'], 'plate_pressure_loss_spec_2P', [E 'PlatePressureLossSpec2P.FrictionFactor']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('plate_thermal_resistance', [init_cond, {'plate_thermal_resistance', 'true'}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('plate_thermal_mass', [init_cond, {'plate_thermal_mass', 'true'}], m0, T0, H0, e0, []);
else
    rows(end+1, :) = add('counter', [init_cond, {'flow_arrangement', [fa 'Counter']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('parallel', [init_cond, {'flow_arrangement', [fa 'Parallel']}], m0, T0, H0, e0, []);
    for a = {'MixedMixed', 'UnmixedUnmixed', 'MixedUnmixed', 'UnmixedMixed'}
        rows(end+1, :) = add(['cross_' a{1}], [init_cond, {'cross_flow_arrangement', [cfa a{1}]}], m0, T0, H0, e0, []);
    end
    rows(end+1, :) = add('evap_counter', [init_evap, {'flow_arrangement', [fa 'Counter']}], m0, T0, H0, ee, ovE);
    rows(end+1, :) = add('colburn_2P', [init_cond, {'tube_heat_coeff_spec_2P', [E 'TubeHeatCoeffSpec2P.Colburn']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('evap_colburn_2P', [init_evap, {'tube_heat_coeff_spec_2P', [E 'TubeHeatCoeffSpec2P.Colburn']}], m0, T0, H0, ee, ovE);
    rows(end+1, :) = add('losscoeff_2P', [init_cond, {'tube_pressure_loss_spec_2P', [E 'TubePressureLossSpec2P.LossCoeff']}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('fouling_2P=0', [init_cond, {'fouling_factor_2P', '0'}], m0, T0, H0, e0, []);
    rows(end+1, :) = add('wall_thermal_mass', [init_cond, {'wall_thermal_mass', 'true'}], m0, T0, H0, e0, []);
    if strcmp(other, 'MA')
        rows(end+1, :) = add('MA_inside_tubes', [init_cond, {'flow_geometry_MA', [E 'FlowGeometryMA.InsideTubes']}], m0, T0, H0, e0, []);
        rows(end+1, :) = add('MA_forward_euler', [init_cond, {'bank_pressure_loss_spec_MA', [E 'BankPressureLossSpec.Euler']}], m0 .* (1 - 2 * ((1:2) == io)), T0, H0, e0, []);
        rows(end+1, :) = add('MA_bank_colburn_euler', [init_cond, {'bank_heat_coeff_spec_MA', [E 'BankHeatCoeffSpec.Colburn'], 'bank_pressure_loss_spec_MA', [E 'BankPressureLossSpec.Euler']}], m0, T0, H0, e0, []);
    else
        g = ['flow_geometry_' other];
        rows(end+1, :) = add([other '_across_tube_bank'], [init_cond, {g, [E 'FlowGeometry' other '.AcrossTubeBank']}], m0, T0, H0, e0, []);
        rows(end+1, :) = add([other '_colburn'], [init_cond, {['tube_heat_coeff_spec_' other], [E 'TubeHeatCoeffSpec.Colburn']}], m0, T0, H0, e0, []);
    end
end
% 선택: skip_tags에 있는 행은 뺀다 (멈추는 행). only_tags가 있으면 그 행만 돌린다.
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

function c = setcell(c, i, v)
% 셀 배열 c의 i번째 칸을 v로 바꾼 사본.
c{i} = v;
end
