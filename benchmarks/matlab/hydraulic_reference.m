function hydraulic_reference(output_folder)
% 작업 058d: 유압 시험 모델 H1, H2, H3의 독립 기준해를 ode89로 구해 CSV로 쓴다.
% 사용: hydraulic_reference()  -> benchmarks/data/hydraulic_reference_H1.csv, H2.csv, H3.csv
% 망을 손으로 풀어 상태 방정식으로 썼다. 압력은 계기 압력 [Pa], 유량은 부피 유량 [m³/s]다.
% H1 상태: 체적실 압력 p2, 피스톤 체적실 압력 p3. n1 압력은 원천 입력 u1이다.
% H2 상태: 탄성 체적실 압력 p1과 지름 증가 Δd, 관성 유량 q, 가변 체적실 압력 p3.
%   관성 유량이 저항 관을 그대로 지나므로 n2 압력은 p3 + Δp_관(q)이다.
% H3 상태: 체적실 압력 p2, IL 체적실 절대 압력 p_IL. n3 압력은 p_IL − 101325 Pa (H-IL 연결)이다.
% 순간 체적 탄성 계수, 조임, 관 손실은 Nuri 구현과 따로, 명세 (docs/tasks/058d-hydraulic.md)의 식으로 썼다.
% 풀이기: ode89, RelTol 1e-13, AbsTol 압력 1e-6 Pa, 유량 1e-16 m³/s, 지름 1e-18 m.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'H1', 'H2', 'H3'};
for k = 1:numel(names)
    spec = hydraulic_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    switch names{k}
        case 'H1'
            x0 = [0; 0];
            tolerance = [1e-6; 1e-6];
        case 'H2'
            x0 = [0; 0; spec.p.q0; 0];
            tolerance = [1e-6; 1e-18; 1e-16; 1e-6];
        case 'H3'
            x0 = [0; spec.p.p_IL0];
            tolerance = [1e-6; 1e-6];
    end
    options = odeset('RelTol', 1e-13, 'AbsTol', tolerance);
    rhs = @(t, x) model_rates(names{k}, spec, t, x);
    [~, states] = ode89(rhs, times, x0, options);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        [~, outputs(i, :)] = model_rates(names{k}, spec, times(i), states(i, :)');
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['hydraulic_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [rate, y] = model_rates(name, spec, t, x)
p = spec.p;
switch name
    case 'H1'
        fluid = hydraulic_fluid(spec.fluid);
        p1 = input_value(spec, 1, t);
        p2 = x(1);
        p3 = x(2);
        % 고정 조임 (압력 비 0.999)과 가변 조임 (Re_cr 12, 넓이 = max(u2, S_min)).
        q12 = orifice_flow(fluid, p.area, 0.7, 'ratio', 0.999, 12, p1, p2);
        area_23 = max(input_value(spec, 2, t), p.min_area);
        q23 = orifice_flow(fluid, area_23, 0.7, 'reynolds', 0.999, 12, p2, p3);
        % 피스톤 체적실 V = max(V_dead + S (x0 + u3), V_dead).
        volume_3 = max(p.V_dead + p.S * (p.x0 + input_value(spec, 3, t)), p.V_dead);
        rate = zeros(2, 1);
        rate(1) = (q12 - q23) * bulk_modulus(fluid, p2, p.k_sh) / p.V2;
        rate(2) = (q23 - p3 / p.R) * bulk_modulus(fluid, p3, p.k_sh) / volume_3;
        y = [q12, fluid.density * q12, p2, p3];
    case 'H2'
        fluid = hydraulic_fluid(spec.fluid);
        p1 = x(1);
        growth = x(2);
        q = x(3);
        p3 = x(4);
        beta_1 = bulk_modulus(fluid, p1, p.k_sh);
        % 탄성 벽: dΔd/dt = (K p − Δd)/τ, V = π (d + Δd)² L/4.
        growth_rate = (p.K * p1 - growth) / p.tau;
        diameter = p.d1 + growth;
        volume_1 = pi * diameter^2 / 4 * p.L1;
        wall_flow = pi * diameter / 2 * p.L1 * (1 + p1 / beta_1) * growth_rate;
        source_flow = input_value(spec, 1, t);
        p2 = p3 + tube_loss(fluid, p, q);
        volume_3 = p.V_dead + max(input_value(spec, 2, t), 0);
        q_out = orifice_flow(fluid, p.area, 0.7, 'reynolds', 0.999, 12, p3, 0);
        rate = zeros(4, 1);
        rate(1) = (source_flow - q - wall_flow) * beta_1 / volume_1;
        rate(2) = growth_rate;
        rate(3) = (p1 - p2) * p.A_in / (fluid.density * p.L_in);
        rate(4) = (q - q_out) * bulk_modulus(fluid, p3, p.k_sh) / volume_3;
        y = [q, fluid.density * q, p1, p3];
    case 'H3'
        fluid = hydraulic_fluid(spec.fluid);
        liquid = fluid_from_spec(struct());
        p2 = x(1);
        p_il = x(2);
        mass_input = input_value(spec, 1, t);
        % n2: 선형 저항 유입, 상수 질량 유량 원천 유입, 질량 유량 원천 (n2 → n3) 유출.
        inflow_2 = (p.p_s - p2) / p.R + p.mdot_c / fluid.density - mass_input / fluid.density;
        % n3 → H-IL 연결 → IL 체적실. 질량 유량 ρ_H q_H.
        flow_3 = mass_input / fluid.density + p.q_c;
        leakage = pi * p.d^4 / 128 / (liquid.nu_atm * p.L) * (p_il - liquid.p_atm);
        rate = zeros(2, 1);
        volume_2 = pi * p.d2^2 / 4 * p.L2;
        rate(1) = inflow_2 * bulk_modulus(fluid, p2, p.k_sh) / volume_2;
        rate(2) = (fluid.density * flow_3 - leakage) / (density_slope(liquid, p_il) * p.V_IL);
        y = [p2, p_il - 101325, p_il];
end
end

function fluid = hydraulic_fluid(values)
% 기본 유압 유체 (Custom Hydraulic Fluid 기본값)에 values를 덮어쓴다.
fluid = struct('density', 850, 'viscosity_kin', 18e-6, 'bulk', 0.8e9, 'alpha', 0.005);
names = fieldnames(values);
for k = 1:numel(names)
    fluid.(names{k}) = values.(names{k});
end
end

function beta = bulk_modulus(fluid, p, k_sh)
% 갇힌 공기를 포함한 순간 체적 탄성 계수.
p_atm = 101325;
p_abs = p_atm + p;
air = (p_atm / p_abs)^(1 / k_sh);
beta = fluid.bulk * (1 + fluid.alpha * air) / (1 + fluid.alpha * air * fluid.bulk / (k_sh * p_abs));
end

function q = orifice_flow(fluid, area, Cd, mode, B_lam, Re_cr, pa, pb)
% q = Cd S sqrt(2/ρ) Δp/(Δp² + p_cr²)^(1/4).
drop = pa - pb;
if strcmp(mode, 'ratio')
    p_cr = (pa + pb + 2 * 101325) / 2 * (1 - B_lam);
else
    p_cr = pi / 4 * (Re_cr * fluid.viscosity_kin / Cd)^2 * fluid.density / area / 2;
end
q = Cd * area * sqrt(2 / fluid.density) * drop / (drop^2 + p_cr^2)^(1 / 4);
end

function loss = tube_loss(fluid, p, q)
% 원형 관: 층류와 난류 (Haaland) 손실을 Re_lam 2000, Re_tur 4000 사이에서 3차 이음.
area = pi * p.d_tube^2 / 4;
length_eff = p.L_tube + p.L_add;
reynolds = abs(q) * p.d_tube / area / fluid.viscosity_kin;
laminar = 64 * fluid.viscosity_kin * length_eff / p.d_tube^2 / area / 2 * fluid.density * q;
if reynolds <= 2000
    loss = laminar;
    return
end
friction = 1 / (-1.8 * log10(6.9 / reynolds + (p.eps / p.d_tube / 3.7)^1.11))^2;
turbulent = friction * length_eff / p.d_tube / area^2 / 2 * fluid.density * q * abs(q);
if reynolds >= 4000
    loss = turbulent;
    return
end
u = (reynolds - 2000) / 2000;
weight = 3 * u^2 - 2 * u^3;
loss = (1 - weight) * laminar + weight * turbulent;
end

function u = input_value(spec, k, t)
row = spec.inputs(k, :);
u = row(1) * sin(2 * pi * row(3) * t + row(4)) + row(2);
end

function fluid = fluid_from_spec(values)
% 기본 물성 (Simscape Isothermal Liquid Properties (IL) 기본값)에 values를 덮어쓴다.
fluid = struct('rho_L_atm', 998.21, 'beta_L_atm', 2.1791e9, 'beta_gain', 6, 'nu_atm', 1.0034e-6, ...
    'air_fraction', 0.005, 'polytropic_index', 1, 'rho_g_atm', 1.225, 'p_crit', 3e6, 'p_atm', 101325, 'p_min', 1, ...
    'linear', false, 'dissolution', false);
names = fieldnames(values);
for k = 1:numel(names)
    fluid.(names{k}) = values.(names{k});
end
end

function theta = air_left(fluid, p)
% 녹지 않은 공기 비: p_atm 이하 1, p_c 이상 0, 사이는 1 − (3u² − 2u³).
if ~fluid.dissolution || p <= fluid.p_atm
    theta = 1;
elseif p >= fluid.p_crit
    theta = 0;
else
    u = (p - fluid.p_atm) / (fluid.p_crit - fluid.p_atm);
    theta = 1 - (3 * u^2 - 2 * u^3);
end
end

function value = liquid_part(fluid, p)
% 액체 밀도 비 ρ_L(p)/ρ_L(p_atm).
if fluid.linear
    value = (1 + fluid.beta_gain * (p - fluid.p_atm) / fluid.beta_L_atm)^(1 / fluid.beta_gain);
else
    value = exp((p - fluid.p_atm) / fluid.beta_L_atm);
end
end

function rho = density(fluid, p)
p = max(p, fluid.p_min);
r = fluid.air_fraction / (1 - fluid.air_fraction);
gas_volume = r * (fluid.p_atm / p)^(1 / fluid.polytropic_index) * air_left(fluid, p);
rho = (fluid.rho_L_atm + r * fluid.rho_g_atm) / (gas_volume + 1 / liquid_part(fluid, p));
end

function slope = density_slope(fluid, p)
% dρ/dp를 중심 차분 없이 해석적으로: ρ = M/S, dρ/dp = −M S′/S².
p = max(p, fluid.p_min);
r = fluid.air_fraction / (1 - fluid.air_fraction);
mass = fluid.rho_L_atm + r * fluid.rho_g_atm;
expansion = r * (fluid.p_atm / p)^(1 / fluid.polytropic_index);
theta = air_left(fluid, p);
if fluid.dissolution && p > fluid.p_atm && p < fluid.p_crit
    span = fluid.p_crit - fluid.p_atm;
    u = (p - fluid.p_atm) / span;
    theta_slope = -6 * u * (1 - u) / span;
else
    theta_slope = 0;
end
liquid = liquid_part(fluid, p);
if fluid.linear
    liquid_slope = (1 + fluid.beta_gain * (p - fluid.p_atm) / fluid.beta_L_atm)^(1 / fluid.beta_gain - 1) / fluid.beta_L_atm;
else
    liquid_slope = liquid / fluid.beta_L_atm;
end
denominator = expansion * theta + 1 / liquid;
denominator_slope = expansion * (theta_slope - theta / (fluid.polytropic_index * p)) - liquid_slope / liquid^2;
slope = -mass * denominator_slope / denominator^2;
end
