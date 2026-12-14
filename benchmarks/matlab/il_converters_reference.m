function il_converters_reference(output_folder)
% 작업 058c: 등온 액체 기계 변환기 시험 모델 C1, C2, C3의 독립 기준해를 ode89로 구해 CSV로 쓴다.
% 사용: il_converters_reference()  -> benchmarks/data/il_converters_reference_C1.csv, C2.csv, C3.csv
% 모든 유량과 힘은 상태와 t의 닫힌 식이다. 운동 방정식은 각 기계 절점의 힘 (토크) 균형을 직접 썼다.
% C1 상태: 변환기 압력 p3, 질량 속도 v, 변위 y = ∫v (변환기 변위 x = x0 + y).
% C2 상태: 변환기 a 압력, 체적실 압력 p3, 축 각속도 ω, 각도 ∫ω. 변환기 b는 압축성이 없어 ṁ_b = ρ(p_nom) D_b ω다.
% C3 상태: 변환기 a 압력, 체적실 압력 p3, 질량 속도 v, 질량 위치 x (시작 0.02 m = 스프링 시작 길이).
% 밀도와 dρ/dp는 Nuri 구현과 따로, 문서의 식 (docs/tasks/058c-il-mechanical-converters.md)으로 썼다.
% 풀이기: ode89, RelTol 1e-13, AbsTol 압력 1e-8 Pa, 속도와 변위 1e-15.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'C1', 'C2', 'C3'};
for k = 1:numel(names)
    spec = il_converters_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    fluid = fluid_from_spec(spec.fluid);
    p = spec.p;
    switch names{k}
        case 'C1'
            x0 = [p.p0; 0; 0];
            tolerance = [1e-8; 1e-15; 1e-15];
        case 'C2'
            x0 = [p.pa0; p.p30; 0; 0];
            tolerance = [1e-8; 1e-8; 1e-15; 1e-15];
        case 'C3'
            x0 = [p.pa0; p.p30; 0; p.L0];
            tolerance = [1e-8; 1e-8; 1e-15; 1e-15];
    end
    options = odeset('RelTol', 1e-13, 'AbsTol', tolerance);
    rhs = @(t, x) model_rates(names{k}, spec, fluid, t, x);
    [~, states] = ode89(rhs, times, x0, options);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        [~, outputs(i, :)] = model_rates(names{k}, spec, fluid, times(i), states(i, :)');
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['il_converters_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [rate, y] = model_rates(name, spec, fluid, t, x)
p = spec.p;
switch name
    case 'C1'
        pressure = x(1);
        velocity = x(2);
        shift = x(3);
        p2 = fluid.p_atm + input_value(spec, 1, t);
        inflow = restriction_flow(fluid, p2, pressure, p.area, inf, 0.64, 150, false);
        volume = p.V0 + p.S * (p.x0 + shift);
        % 체적 변화: (dρ/dp) V dp/dt + ρ S v = ṁ. 질량: m dv/dt = S (p − p_atm) − k y − c v.
        rate = zeros(3, 1);
        rate(1) = (inflow - density(fluid, pressure) * p.S * velocity) / (density_slope(fluid, pressure) * volume);
        rate(2) = (p.S * (pressure - fluid.p_atm) - p.k * shift - p.c * velocity) / p.m;
        rate(3) = velocity;
        y = [inflow, pressure, velocity, shift];
    case 'C2'
        pressure_a = x(1);
        pressure_3 = x(2);
        speed = x(3);
        p1 = p.p_res + input_value(spec, 1, t);
        conductance = pi * p.d^4 / 128 / (fluid.nu_atm * p.L);
        inflow = conductance * (p1 - pressure_a);
        outflow = conductance * (pressure_3 - p.p_res);
        % 변환기 a: 음 방향이므로 G_a = −D_a, V_a = V_dead + G_a u2.
        gain_a = -p.Da;
        volume_a = p.Va + gain_a * input_value(spec, 2, t);
        % 변환기 b: G_b = D_b, A로 들어가는 유량 ρ(p_nom) G_b ω.
        gain_b = p.Db;
        flow_b = density(fluid, p.p_nom_b) * gain_b * speed;
        rate = zeros(4, 1);
        rate(1) = (inflow - density(fluid, pressure_a) * gain_a * speed) / (density_slope(fluid, pressure_a) * volume_a);
        rate(2) = (-flow_b - outflow) / (density_slope(fluid, pressure_3) * p.V3);
        % 축: J dω/dt = −c ω − G_a (p_env,a − p_a) − G_b (p_atm − p_3).
        rate(3) = (-p.c * speed - gain_a * (p.p_env_a - pressure_a) - gain_b * (fluid.p_atm - pressure_3)) / p.J;
        rate(4) = speed;
        y = [pressure_a, pressure_3, speed, x(4)];
    case 'C3'
        pressure_a = x(1);
        pressure_3 = x(2);
        velocity = x(3);
        position = x(4);
        p1 = fluid.p_atm + input_value(spec, 1, t);
        inflow = restriction_flow(fluid, p1, pressure_a, p.area, inf, 0.64, 150, false);
        conductance = pi * p.d^4 / 128 / (fluid.nu_atm * p.L);
        outflow = conductance * (pressure_3 - fluid.p_atm);
        % 변환기 a (B = 세계, F = 질량): V_a = V_dead + S_a x, dV/dt = S_a v.
        volume_a = p.Va + p.Sa * position;
        % 변환기 b (B = 질량, F = 세계): 길이 −x, Af로 들어가는 유량 ρ(p_nom) S_b (0 − v).
        flow_b = -density(fluid, p.p_nom_b) * p.Sb * velocity;
        rate = zeros(4, 1);
        rate(1) = (inflow - density(fluid, pressure_a) * p.Sa * velocity) / (density_slope(fluid, pressure_a) * volume_a);
        rate(2) = (-flow_b - outflow) / (density_slope(fluid, pressure_3) * p.V3);
        % 질량: m dv/dt = −k (x − x_rest) − b v + S_a (p_a − p_atm) − S_b (p_3 − p_env,b).
        rate(3) = (-p.k * (position - p.rest) - p.c * velocity + p.Sa * (pressure_a - fluid.p_atm) ...
            - p.Sb * (pressure_3 - p.p_env_b)) / p.m;
        rate(4) = velocity;
        y = [pressure_a, pressure_3, velocity, position];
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

function u = input_value(spec, k, t)
row = spec.inputs(k, :);
u = row(1) * sin(2 * pi * row(3) * t + row(4)) + row(2);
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
