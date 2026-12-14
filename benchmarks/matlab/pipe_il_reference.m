function pipe_il_reference(output_folder)
% 작업 058b: Pipe (IL) 시험 모델 P1, P2의 독립 기준해를 ode89로 구해 CSV로 쓴다.
% 사용: pipe_il_reference()  -> benchmarks/data/pipe_il_reference_P1.csv, P2.csv
% P1 상태: 관 1 압력 p_I. 관 유량은 마찰 손실 Δp(ṁ)를 fzero로 거꾸로 풀고, 절점 n3 압력은 n3의 질량 보존을 fzero로 푼다.
% P2 상태: 관 1 압력과 두 포트 유량 (관성), 체적실 압력, 관 2 압력. 관 2 유량만 거꾸로 푼다.
% 밀도, dρ/dp, 체적 탄성 계수, 마찰 손실은 Nuri 구현과 따로, 문서의 식 (docs/tasks/058b-pipe-il.md)으로 썼다.
% 풀이기: ode89, RelTol 1e-13, AbsTol 압력 1e-8 Pa, 유량 1e-14 kg/s.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'P1', 'P2'};
for k = 1:numel(names)
    spec = pipe_il_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    fluid = fluid_from_spec(spec.fluid);
    p = spec.p;
    if strcmp(names{k}, 'P1')
        x0 = p.p01;
        tolerance = 1e-8;
    else
        x0 = [p.p01; p.m01; -p.m01; p.pV; p.p02];
        tolerance = [1e-8; 1e-14; 1e-14; 1e-8; 1e-8];
    end
    options = odeset('RelTol', 1e-13, 'AbsTol', tolerance);
    rhs = @(t, x) model_rates(names{k}, spec, fluid, t, x);
    [~, states] = ode89(rhs, times, x0, options);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        [~, outputs(i, :)] = model_rates(names{k}, spec, fluid, times(i), states(i, :)');
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['pipe_il_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [rate, y] = model_rates(name, spec, fluid, t, x)
p = spec.p;
nu = fluid.nu_atm;
if strcmp(name, 'P1')
    pipe1 = pipe_geometry(p.L1, p.S1, p.D1, p.La1, p.e1);
    pipe2 = pipe_geometry(p.L2, p.S2, p.D2, p.La2, p.e2);
    inside = x(1);
    rho_inside = density(fluid, inside);
    half1 = (pipe1.L + pipe1.La) / 2;
    p2 = p.p_res + input_value(spec, 1, t);
    p4 = p.p_res;
    flow_a = invert_loss(pipe1, nu, rho_inside, half1, p2 - inside);
    % n3: ṁ_B(p3) + ṁ_2(p3) = 0. ṁ_B는 관 1의 B 포트로 들어가는 유량, ṁ_2는 관 2의 A 포트로 들어가는 유량.
    balance = @(p3) invert_loss(pipe1, nu, rho_inside, half1, p3 - inside) + ...
        invert_loss(pipe2, nu, density(fluid, (p3 + p4) / 2), pipe2.L + pipe2.La, p3 - p4);
    if inside == p4
        p3 = inside;
    else
        p3 = fzero(balance, sort([inside, p4]), optimset('TolX', 0));
    end
    flow_b = invert_loss(pipe1, nu, rho_inside, half1, p3 - inside);
    rate = (flow_a + flow_b) / (pipe1.L * pipe1.S * density_slope(fluid, inside));
    rho3 = density(fluid, p3);
    y = [flow_a, rho3, bulk_modulus(fluid, p3), air_left(fluid, p3), nu * rho3, nu];
else
    pipe1 = pipe_geometry(p.L1, p.S1, p.D1, p.La1, p.e1);
    pipe2 = pipe_geometry(p.L2, p.S2, p.D2, p.La2, p.e2);
    inside1 = x(1);
    flow_a1 = x(2);
    flow_b1 = x(3);
    chamber = x(4);
    inside2 = x(5);
    p1 = p.p_res + input_value(spec, 1, t);
    p4 = max(input_value(spec, 2, t), fluid.p_min);
    rho1 = density(fluid, inside1);
    half1 = (pipe1.L + pipe1.La) / 2;
    inertance = pipe1.L / (2 * pipe1.S);
    rho2 = density(fluid, inside2);
    half2 = (pipe2.L + pipe2.La) / 2;
    flow_a2 = invert_loss(pipe2, nu, rho2, half2, chamber - inside2);
    flow_b2 = invert_loss(pipe2, nu, rho2, half2, p4 - inside2);
    rate = zeros(5, 1);
    rate(1) = (flow_a1 + flow_b1) / (pipe1.L * pipe1.S * density_slope(fluid, inside1));
    rate(2) = (p1 - inside1 - friction_loss(pipe1, nu, flow_a1, rho1, half1)) / inertance;
    rate(3) = (chamber - inside1 - friction_loss(pipe1, nu, flow_b1, rho1, half1)) / inertance;
    rate(4) = (-flow_b1 - flow_a2) / (p.V * density_slope(fluid, chamber));
    rate(5) = (flow_a2 + flow_b2) / (pipe2.L * pipe2.S * density_slope(fluid, inside2));
    y = [density(fluid, p1), bulk_modulus(fluid, p1), air_left(fluid, p1), chamber, flow_a2];
end
end

function pipe = pipe_geometry(L, S, D, La, roughness)
pipe = struct('L', L, 'S', S, 'D', D, 'La', La, 'roughness', roughness, 'Re_lam', 2000, 'Re_tur', 4000, 'shape', 64);
end

function loss = friction_loss(pipe, nu, m, rho, length)
% 벽 마찰 손실: 층류 ṁ ν f_s L/(2 D² S), 난류 ṁ|ṁ| f L/(2 ρ D S²), Haaland f, Re 2000~4000에서 3차 이음.
Re = abs(m) * pipe.D / (pipe.S * nu * rho);
laminar = m * nu * pipe.shape * length / (2 * pipe.D^2 * pipe.S);
f = 1 / (-1.8 * log10(6.9 / max(Re, 1) + (pipe.roughness / pipe.D / 3.7)^1.11))^2;
turbulent = m * abs(m) * f * length / (2 * rho * pipe.D * pipe.S^2);
if Re <= pipe.Re_lam
    loss = laminar;
elseif Re >= pipe.Re_tur
    loss = turbulent;
else
    u = (Re - pipe.Re_lam) / (pipe.Re_tur - pipe.Re_lam);
    w = 3 * u^2 - 2 * u^3;
    loss = (1 - w) * laminar + w * turbulent;
end
end

function m = invert_loss(pipe, nu, rho, length, drop)
% Δp(ṁ) = drop의 해. Δp는 ṁ에 단조 증가하고 |Δp| ≥ 층류 손실이므로 |ṁ| ≤ |drop|/층류 계수다 (반올림 여유 1 %).
if drop == 0
    m = 0;
    return
end
bound = 1.01 * abs(drop) / (nu * pipe.shape * length / (2 * pipe.D^2 * pipe.S));
m = fzero(@(flow) friction_loss(pipe, nu, flow, rho, length) - drop, sort([0, sign(drop) * bound]), optimset('TolX', 0));
end

function beta = bulk_modulus(fluid, p)
% 혼합물의 등온 체적 탄성 계수 (Simscape 문서의 형태): β_L (e + r_p)/(e + r_d) 등.
p = max(p, fluid.p_min);
x = p - fluid.p_atm;
if fluid.air_fraction == 0
    if fluid.linear
        beta = fluid.beta_L_atm + fluid.beta_gain * x;
    else
        beta = fluid.beta_L_atm;
    end
    return
end
r = fluid.air_fraction / (1 - fluid.air_fraction);
theta = air_left(fluid, p);
if fluid.dissolution && p > fluid.p_atm && p < fluid.p_crit
    theta_slope = 6 * (p - fluid.p_atm) * (p - fluid.p_crit) / (fluid.p_crit - fluid.p_atm)^3;
else
    theta_slope = 0;
end
expansion = r * (fluid.p_atm / p)^(1 / fluid.polytropic_index);
gas = expansion * theta;
gas_stiffness = fluid.beta_L_atm * expansion * (theta / (p * fluid.polytropic_index) - theta_slope);
if fluid.linear
    stretch = 1 + fluid.beta_gain * x / fluid.beta_L_atm;
    e = stretch^(-1 / fluid.beta_gain);
    beta = fluid.beta_L_atm * (e + gas) / (e / stretch + gas_stiffness);
else
    e = exp(-x / fluid.beta_L_atm);
    beta = fluid.beta_L_atm * (e + gas) / (e + gas_stiffness);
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
