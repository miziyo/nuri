function isothermal_liquid_basic_reference(output_folder)
% 작업 058a: 등온 액체 기본 망 시험 모델 I1, I2의 독립 기준해를 ode89로 구해 CSV로 쓴다.
% 사용: isothermal_liquid_basic_reference()  -> benchmarks/data/isothermal_liquid_basic_reference_I1.csv, I2.csv
% 상태는 체적실 압력 p 하나다. 다른 절점 압력은 원천과 저장조로 정해지므로 모든 유량이 p와 t의 닫힌 식이다.
% 유동 저항 p_A − p_B = k ṁ √(ṁ² + ṁ_lam²)는 s = ṁ²에 대한 2차식으로 풀어 ṁ를 닫힌 식으로 구한다.
% 밀도 ρ(p)와 dρ/dp는 Nuri 구현과 따로, 문서의 식 (docs/tasks/058a-isothermal-liquid-basic.md)으로 썼다.
% 풀이기: ode89, RelTol 1e-13, AbsTol 1e-8 Pa.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'I1', 'I2'};
for k = 1:numel(names)
    spec = isothermal_liquid_basic_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    fluid = fluid_from_spec(spec.fluid);
    options = odeset('RelTol', 1e-13, 'AbsTol', 1e-8);
    rhs = @(t, p) chamber_rate(names{k}, spec, fluid, t, p);
    [~, pressure] = ode89(rhs, times, spec.p.p0, options);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        outputs(i, :) = model_outputs(names{k}, spec, fluid, times(i), pressure(i));
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['isothermal_liquid_basic_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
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

function rate = chamber_rate(name, spec, fluid, t, p)
inflow = chamber_inflow(name, spec, fluid, t, p);
rate = inflow / (spec.p.V * density_slope(fluid, p));
end

function inflow = chamber_inflow(name, spec, fluid, t, p)
q = spec.p;
switch name
    case 'I1'
        upstream = fluid.p_atm + input_value(spec, 1, t);
        restriction = restriction_flow(fluid, upstream, p, q.area, Inf, q.Cd, q.Re_c, false);
        resistance = resistance_flow(p - fluid.p_atm, q.dp_nom / q.mdot_nom^2, q.lam * q.mdot_nom);
        leakage = pi * q.d^4 / 128 / (fluid.nu_atm * q.L) * (p - fluid.p_atm);
        inflow = restriction - resistance - leakage;
    case 'I2'
        source = volumetric_source_flow(fluid, input_value(spec, 1, t), q.p_res, p);
        area = min(max(input_value(spec, 2, t), q.min_area), q.max_area);
        downstream = max(input_value(spec, 3, t), fluid.p_min);
        restriction = restriction_flow(fluid, p, downstream, area, q.port_area, q.Cd, q.Re_c, true);
        annular = pi * (q.d_out^4 - q.d_in^4 - (q.d_out^2 - q.d_in^2)^2 / log(q.d_out / q.d_in)) / 128;
        leakage = annular / (fluid.nu_atm * q.L) * (p - q.p_res);
        custom = (density(fluid, p) + density(fluid, downstream)) / 2 * (p - downstream) / q.R;
        inflow = source - restriction - leakage - custom + q.mdot;
end
end

function y = model_outputs(name, spec, fluid, t, p)
q = spec.p;
switch name
    case 'I1'
        upstream = fluid.p_atm + input_value(spec, 1, t);
        restriction = restriction_flow(fluid, upstream, p, q.area, Inf, q.Cd, q.Re_c, false);
        y = [restriction, restriction / density(fluid, upstream), p];
    case 'I2'
        source = volumetric_source_flow(fluid, input_value(spec, 1, t), q.p_res, p);
        downstream = max(input_value(spec, 3, t), fluid.p_min);
        y = [source / density(fluid, p), p - fluid.p_atm, p - downstream];
end
end

function u = input_value(spec, k, t)
row = spec.inputs(k, :);
u = row(1) * sin(2 * pi * row(3) * t + row(4)) + row(2);
end

function m = volumetric_source_flow(fluid, volume_rate, pressure_a, pressure_b)
% A에서 B로 부피 유량 V: V ≥ 0이면 B 쪽, 아니면 A 쪽 밀도를 쓴다.
if volume_rate >= 0
    m = volume_rate * density(fluid, pressure_b);
else
    m = volume_rate * density(fluid, pressure_a);
end
end

function m = resistance_flow(drop, k, laminar_flow)
% Δp = k ṁ √(ṁ² + ṁ_l²) -> ṁ² = (−ṁ_l² + √(ṁ_l⁴ + 4 Δp²/k²))/2, ṁ의 부호는 Δp의 부호.
square = (-laminar_flow^2 + sqrt(laminar_flow^4 + 4 * drop^2 / k^2)) / 2;
m = sign(drop) * sqrt(square);
end

function m = restriction_flow(fluid, pressure_a, pressure_b, area, port_area, Cd, Re_c, recovery)
average = (density(fluid, pressure_a) + density(fluid, pressure_b)) / 2;
if isinf(port_area)
    ratio = 0;
else
    ratio = area / port_area;
end
if recovery
    root = sqrt(1 - ratio^2 * (1 - Cd^2));
    loss = (root - Cd * ratio) / (root + Cd * ratio);
else
    loss = 1;
end
drop = pressure_a - pressure_b;
critical = pi / 4 * average / (2 * area) * (Re_c * fluid.nu_atm / Cd)^2;
m = drop / (drop^2 + critical^2)^(1/4) * sqrt(2 * average / (loss * (1 - ratio^2))) * Cd * area;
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
