function thermal_liquid_basic_reference(output_folder, names, rel_tol)
% 작업 059a: 열액체 기본 망 시험 모델의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: thermal_liquid_basic_reference() -> benchmarks/data/reference_thermal_liquid_basic_<이름>.csv
% 식은 Nuri 코드와 따로, 포트 대류를 닫힌 꼴로 소거해 손으로 세웠다.
% - 포트 대류: M = √(ṁ² + 4G²), ṁ± = (M ± ṁ)/2, G = k_cv S/√(4S/π).
%   풍상 온도 T_c는 u(T_c, p) = (ṁ⁺ u(T_node, p) + ṁ⁻ u_I)/M의 1차원 뉴턴 해다.
%   포트 에너지 유량 Φ = ṁ⁺ u(T_node, p) − ṁ⁻ u_I + ṁ p/ρ(T_c, p).
% - 물성: 액체 표에서 혼합물 ρ, β, α, ν를 만들고 griddedInterpolant (선형, 선형 연장)로 읽는다.
%   ν, μ, k, Pr은 격자 끝으로 자른다 (가장 가까운 값 연장).
% - 대수 미지수는 매 상태 미분 계산에서 유한 차분 야코비안 뉴턴으로 푼다 (상대 걸음 1e-15 또는 더 줄지 않을 때까지).

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'T1', 'T2'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
for k = 1:numel(names)
    spec = thermal_liquid_basic_models(names{k});
    switch names{k}
        case 'T1'
            [t, y] = solve_t1(spec, rel_tol);
        case 'T2'
            [t, y] = solve_t2(spec, rel_tol);
    end
    file_id = fopen(fullfile(output_folder, ['reference_thermal_liquid_basic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function props = fluid_properties(f)
% 혼합물 표와 보간기를 만든다.
[TT, PP] = ndgrid(f.T, f.p);
rho_atm = interpn(f.T, f.p, f.rho, f.T_atm, f.p_atm, 'linear');
if f.dissolution
    s = min(max((PP - f.p_atm) / (f.p_crit - f.p_atm), 0), 1);
    theta = 1 - (3 * s.^2 - 2 * s.^3);
    dtheta = 6 * (PP - f.p_atm) .* (PP - f.p_crit) / (f.p_crit - f.p_atm)^3;
    dtheta(PP <= f.p_atm | PP >= f.p_crit) = 0;
else
    theta = ones(size(PP));
    dtheta = zeros(size(PP));
end
a = f.air_fraction;
gas = a * f.p_atm / f.T_atm;
liquid = (1 - a) * rho_atm;
w = gas * TT .* theta ./ PP;
rho_mix = f.rho .* (gas / f.R_air + liquid) ./ (w .* f.rho + liquid);
beta_mix = (w .* f.rho + liquid) ./ (gas * TT .* (theta ./ PP.^2 - dtheta ./ PP) .* f.rho .* f.beta + liquid) .* f.beta;
weight = w ./ (w + liquid ./ f.rho);
alpha_mix = weight ./ TT + (1 - weight) .* f.alpha;
nu_mix = f.nu .* f.rho ./ rho_mix;
make = @(table) griddedInterpolant({f.T, f.p}, table, 'linear', 'linear');
props.rho = make(rho_mix);
props.beta = make(beta_mix);
props.alpha = make(alpha_mix);
props.u = make(f.u);
props.cp = make(f.cp);
clampT = @(T) min(max(T, f.T(1)), f.T(end));
clampp = @(p) min(max(p, f.p(1)), f.p(end));
nu_i = make(nu_mix);
mu_i = make(f.nu .* f.rho);
k_i = make(f.k);
pr_i = make(f.cp .* f.nu .* f.rho ./ f.k);
props.nu = @(T, p) nu_i(clampT(T), clampp(p));
props.mu = @(T, p) mu_i(clampT(T), clampp(p));
props.k = @(T, p) k_i(clampT(T), clampp(p));
props.Pr = @(T, p) pr_i(clampT(T), clampp(p));
cp_i = make(f.cp);
props.k_cv = k_i(clampT(293.15), clampp(f.p_atm)) / cp_i(clampT(293.15), clampp(f.p_atm));
props.f = f;
end

function G = conductance(props, area)
G = props.k_cv * area / sqrt(4 * area / pi);
end

function [Phi, rho_c, T_c] = port(props, G, mdot, T_node, p, u_inside)
% 포트로 들어가는 ṁ, 절점 온도 T_node, 압력 p, 부품 안 내부 에너지 u_I의 에너지 유량.
M = sqrt(mdot^2 + 4 * G^2);
plus = (M + mdot) / 2;
minus = (M - mdot) / 2;
u_in = props.u(T_node, p);
target = (plus * u_in + minus * u_inside) / M;
T_c = T_node;
for iteration = 1:60
    h = 1e-6 * max(1, abs(T_c));
    slope = (props.u(T_c + h, p) - props.u(T_c - h, p)) / (2 * h);
    step = (props.u(T_c, p) - target) / slope;
    T_c = T_c - step;
    if abs(step) <= 1e-15 * abs(T_c)
        break
    end
end
rho_c = props.rho(T_c, p);
Phi = plus * u_in - minus * u_inside + mdot * p / rho_c;
end

function z = newton(residual, z)
% 유한 차분 야코비안 뉴턴. 미지수마다 척도를 써서 차분 간격을 정한다.
n = numel(z);
previous = inf;
for iteration = 1:40
    F = residual(z);
    J = zeros(n);
    for k = 1:n
        h = 1e-7 * max(1e-3, abs(z(k)));
        zp = z;
        zp(k) = zp(k) + h;
        zm = z;
        zm(k) = zm(k) - h;
        J(:, k) = (residual(zp) - residual(zm)) / (2 * h);
    end
    step = J \ F;
    z = z - step;
    size_ratio = max(abs(step) ./ max(1e-3, abs(z)));
    if size_ratio <= 1e-15 || (size_ratio < 1e-11 && size_ratio >= previous)
        return
    end
    previous = size_ratio;
end
end

function [t, y] = solve_t1(spec, rel_tol)
props = fluid_properties(spec.fluid);
p = spec.p;
f = spec.fluid;
G_in = conductance(props, p.area_in);
u_res = props.u(p.T0, p.p0);
u_atm = props.u(f.T_atm, f.p_atm);
K = p.dp_nom / p.mdot_nom^2;
m_lam = 1e-3 * p.mdot_nom;
r = p.S / p.area_in;
Cd = p.Cd;
lambda = (sqrt(1 - r^2 * (1 - Cd^2)) - Cd * r) / (sqrt(1 - r^2 * (1 - Cd^2)) + Cd * r);
loss = (1 - r^2) * lambda / 2;
c_v = p.Re_c * sqrt(pi / (4 * p.S)) / Cd;
input = @(t) spec.inputs(1, 1) * sin(2 * pi * spec.inputs(1, 3) * t + spec.inputs(1, 4)) + spec.inputs(1, 2);
persistent_z = [0.3; 0.2; p.T0; p.T0; p.T0; p.Tc0; f.T_atm; u_res; u_res; u_res];

    function [F, out] = algebra(z, x, t)
        % z = [ṁ, ṁ_b, T0, T1, T3, T4, T5, u_Is, u_Ir, u_Ib], x = [p_ch, T_ch, T_m].
        mdot = z(1); mb = z(2); T0n = z(3); T1n = z(4); T3n = z(5); T4n = z(6); T5n = z(7);
        u_s = z(8); u_r = z(9); u_b = z(10);
        p_ch = x(1); T_ch = x(2);
        u_ch = props.u(T_ch, p_ch);
        dp = input(t);
        p0n = p.p0;
        p1n = p0n + dp;
        % 저장조 (들어오는 질량 유량 −ṁ).
        Phi_res = port(props, G_in, -mdot, T0n, p0n, u_res);
        % 압력 원천 n0 -> n1.
        [Phi_sA, rho_sA] = port(props, G_in, mdot, T0n, p0n, u_s);
        [Phi_sB, rho_sB] = port(props, G_in, -mdot, T1n, p1n, u_s);
        power = mdot * dp / ((rho_sA + rho_sB) / 2);
        % 국부 조임 n2 (= n1) -> n3.
        [Phi_rA, rho_rA, T_rA] = port(props, G_in, mdot, T1n, p1n, u_r);
        [Phi_rB, rho_rB, T_rB] = port(props, G_in, -mdot, T3n, p_ch, u_r);
        rho_bar = (rho_rA + rho_rB) / 2;
        nu_bar = (props.nu(T_rA, p1n) + props.nu(T_rB, p_ch)) / 2;
        v = mdot / (Cd * rho_bar * p.S);
        v_c = c_v * nu_bar;
        % 체적실 포트.
        Phi_c3 = port(props, G_in, mdot, T3n, p_ch, u_ch);
        Phi_c4 = port(props, G_in, -mb, T4n, p_ch, u_ch);
        % 유동 저항 n4 -> n5와 대기 저장조.
        Phi_bA = port(props, G_in, mb, T4n, p_ch, u_b);
        Phi_bB = port(props, G_in, -mb, T5n, f.p_atm, u_b);
        Phi_out = port(props, G_in, mb, T5n, f.p_atm, u_atm);
        F = [
            (p1n - p_ch - loss * rho_bar * v * sqrt(v^2 + v_c^2)) / 1e5
            (p_ch - f.p_atm - K * mb * sqrt(mb^2 + m_lam^2)) / 1e5
            (Phi_res + Phi_sA) / 1e4
            (Phi_sB + Phi_rA) / 1e4
            (Phi_rB + Phi_c3) / 1e4
            (Phi_c4 + Phi_bA) / 1e4
            (Phi_bB + Phi_out) / 1e4
            (Phi_sA + Phi_sB + power) / 1e4
            (Phi_rA + Phi_rB) / 1e4
            (Phi_bA + Phi_bB) / 1e4
            ];
        out.mass_in = mdot - mb;
        out.energy_in = Phi_c3 + Phi_c4;
        out.Phi_sensor = Phi_rA;
        out.p1 = p1n;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z);
        [~, out] = algebra(persistent_z, x, t);
        Q = (x(3) - x(2)) / p.R_th;
        [dp_dt, dT_dt] = chamber_rates(props, p.V, x(1), x(2), out.mass_in, out.energy_in + Q);
        dTm = -Q / (p.m_th * p.c_th);
        dx = [dp_dt; dT_dt; dTm];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-11]);
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; p.Tm0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z);
    [~, out] = algebra(persistent_z, X(i, :)', t(i));
    z = persistent_z;
    T1n = z(4);
    p1n = out.p1;
    rho1 = props.rho(T1n, p1n);
    y(i, :) = [z(1), z(1) / rho1, out.Phi_sensor, X(i, 1), z(5), X(i, 1), z(6), ...
        props.u(T1n, p1n), rho1, props.cp(T1n, p1n), props.mu(T1n, p1n), props.nu(T1n, p1n), ...
        props.k(T1n, p1n), props.Pr(T1n, p1n)];
end
end

function [t, y] = solve_t2(spec, rel_tol)
% T2: 입력 저장조 n0 → 가변 국부 조임 → 3포트 체적실 (A n1, B n2, C n3) → B: 부피 유량 원천 → n4 → 센서 → 대기,
% C: 유동 저항 → 대기 n6. 체적실 포트 압력은 모두 체적실 압력이다. 센서 n4 = n5 (p, T 같음).
props = fluid_properties(spec.fluid);
p = spec.p;
f = spec.fluid;
G_in = conductance(props, p.area_in);
u_atm = props.u(f.T_atm, f.p_atm);
K = p.dp_nom / p.mdot_nom^2;
m_lam = 1e-3 * p.mdot_nom;
Cd = p.Cd;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
u_start = props.u(p.Tc0, p.pc0);
% z = [ṁ_r, ṁ_s, ṁ_b, T0, T1, T2, T3, T4, T6, u_Ir, u_Is, u_Ib].
persistent_z = [0; 0.14; 0.265; 330; 325; p.Tc0; p.Tc0; p.Tc0; p.Tc0; u_start; u_start; u_start];

    function [F, out] = algebra(z, x, t)
        m_r = z(1); m_s = z(2); m_b = z(3);
        T0n = z(4); T1n = z(5); T2n = z(6); T3n = z(7); T4n = z(8); T6n = z(9);
        u_r = z(10); u_s = z(11); u_b = z(12);
        p_ch = x(1); T_ch = x(2);
        u_ch = props.u(T_ch, p_ch);
        % 저장조: 입력을 표 범위로 자른다.
        p0n = min(max(signal(1, t), f.p(1)), f.p(end));
        T_res = min(max(signal(2, t), f.T(1)), f.T(end));
        u_res = props.u(T_res, p0n);
        S = signal(3, t);
        volume_flow = signal(4, t);
        % 국부 조임 n0 → n1 (S는 최소·최대 면적 안에 있다).
        r = S / p.area_in;
        lambda = (sqrt(1 - r^2 * (1 - Cd^2)) - Cd * r) / (sqrt(1 - r^2 * (1 - Cd^2)) + Cd * r);
        loss = (1 - r^2) * lambda / 2;
        c_v = p.Re_c * sqrt(pi / (4 * S)) / Cd;
        Phi_res = port(props, G_in, -m_r, T0n, p0n, u_res);
        [Phi_rA, rho_rA, T_rA] = port(props, G_in, m_r, T0n, p0n, u_r);
        [Phi_rB, rho_rB, T_rB] = port(props, G_in, -m_r, T1n, p_ch, u_r);
        rho_bar = (rho_rA + rho_rB) / 2;
        nu_bar = (props.nu(T_rA, p0n) + props.nu(T_rB, p_ch)) / 2;
        v = m_r / (Cd * rho_bar * S);
        v_c = c_v * nu_bar;
        % 체적실 포트 A, B, C.
        Phi_cA = port(props, G_in, m_r, T1n, p_ch, u_ch);
        Phi_cB = port(props, G_in, -m_s, T2n, p_ch, u_ch);
        Phi_cC = port(props, G_in, -m_b, T3n, p_ch, u_ch);
        % 부피 유량 원천 n2 → n4. V > 0이면 B 쪽 풍상 밀도로 ṁ = V ρ_cB.
        [Phi_sA, rho_sA] = port(props, G_in, m_s, T2n, p_ch, u_s);
        [Phi_sB, rho_sB] = port(props, G_in, -m_s, T4n, f.p_atm, u_s);
        power = m_s * (f.p_atm - p_ch) / ((rho_sA + rho_sB) / 2);
        Phi_out = port(props, G_in, m_s, T4n, f.p_atm, u_atm);
        % 유동 저항 n3 → n6과 대기 저장조.
        Phi_bA = port(props, G_in, m_b, T3n, p_ch, u_b);
        Phi_bB = port(props, G_in, -m_b, T6n, f.p_atm, u_b);
        Phi_drain = port(props, G_in, m_b, T6n, f.p_atm, u_atm);
        F = [
            (p0n - p_ch - loss * rho_bar * v * sqrt(v^2 + v_c^2)) / 1e5
            m_s - volume_flow * rho_sB
            (p_ch - f.p_atm - K * m_b * sqrt(m_b^2 + m_lam^2)) / 1e5
            (Phi_res + Phi_rA) / 1e4
            (Phi_rB + Phi_cA) / 1e4
            (Phi_cB + Phi_sA) / 1e4
            (Phi_cC + Phi_bA) / 1e4
            (Phi_sB + Phi_out) / 1e4
            (Phi_bB + Phi_drain) / 1e4
            (Phi_rA + Phi_rB) / 1e4
            (Phi_sA + Phi_sB + power) / 1e4
            (Phi_bA + Phi_bB) / 1e4
            ];
        out.mass_in = m_r - m_s - m_b;
        out.energy_in = Phi_cA + Phi_cB + Phi_cC;
        out.Phi_sensor = Phi_out;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z);
        [~, out] = algebra(persistent_z, x, t);
        Q = (x(3) - x(2)) / p.R_th;
        [dp_dt, dT_dt] = chamber_rates(props, p.V, x(1), x(2), out.mass_in, out.energy_in + Q);
        dTm = -Q / (p.m_th * p.c_th);
        dx = [dp_dt; dT_dt; dTm];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-11]);
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; p.Tm0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z);
    [~, out] = algebra(persistent_z, X(i, :)', t(i));
    z = persistent_z;
    T1n = z(5);
    p_ch = X(i, 1);
    y(i, :) = [z(2), out.Phi_sensor, p_ch - f.p_atm, T1n, props.rho(T1n, p_ch), props.mu(T1n, p_ch), ...
        props.k(T1n, p_ch), p_ch, z(7)];
end
end

function [dp_dt, dT_dt] = chamber_rates(props, V, p, T, mass_in, energy_in)
rho = props.rho(T, p);
u = props.u(T, p);
beta = props.beta(T, p);
alpha = props.alpha(T, p);
cp = props.cp(T, p);
h = u + p / rho;
A = [rho * V / beta, -rho * V * alpha; (rho * h / beta - T * alpha) * V, (cp - h * alpha) * rho * V];
rates = A \ [mass_in; energy_in];
dp_dt = rates(1);
dT_dt = rates(2);
end
