function thermal_liquid_pipe_reference(output_folder, names, rel_tol)
% 작업 059b: 열액체 관과 기계 변환기 시험 모델 P1, C1의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: thermal_liquid_pipe_reference() -> benchmarks/data/reference_thermal_liquid_pipe_<이름>.csv
% 식은 Nuri 코드와 따로, Simscape 소스 (pipe.ssc, pipe_friction.ssc, pipe_convection.ssc,
% translational/rotational_mechanical_converter.ssc)를 보고 손으로 세웠다.
% - 포트 대류: M = √(ṁ² + 4G²), ṁ± = (M ± ṁ)/2, G = k_cv S/L, L = min(길이 척도, 5√(4S/π)).
%   풍상 온도 T_c는 u(T_c, p) = (ṁ⁺ u(T_node, p) + ṁ⁻ u_I)/M의 1차원 뉴턴 해다. Φ = ṁ⁺ u_in − ṁ⁻ u_I + ṁ p/ρ(T_c, p).
% - 물성: thermal_liquid_basic_reference.m과 같은 방법 (혼합물 표, griddedInterpolant, μ, k, Pr은 격자 끝으로 자름).
% - 대수 미지수는 매 상태 미분 계산에서 유한 차분 야코비안 뉴턴으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'P1', 'C1'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
for k = 1:numel(names)
    spec = thermal_liquid_pipe_models(names{k});
    switch names{k}
        case 'P1'
            [t, y] = solve_p1(spec, rel_tol);
        case 'C1'
            [t, y] = solve_c1(spec, rel_tol);
    end
    file_id = fopen(fullfile(output_folder, ['reference_thermal_liquid_pipe_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function props = fluid_properties(f)
% 혼합물 표와 보간기를 만든다 (공기 용해 없음).
[TT, PP] = ndgrid(f.T, f.p);
rho_atm = interpn(f.T, f.p, f.rho, f.T_atm, f.p_atm, 'linear');
a = f.air_fraction;
gas = a * f.p_atm / f.T_atm;
liquid = (1 - a) * rho_atm;
w = gas * TT ./ PP;
rho_mix = f.rho .* (gas / f.R_air + liquid) ./ (w .* f.rho + liquid);
beta_mix = (w .* f.rho + liquid) ./ (gas * TT ./ PP.^2 .* f.rho .* f.beta + liquid) .* f.beta;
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

function G = conductance(props, area, length_scale)
% 포트 대류의 열전도 계수. 길이 척도가 없으면 √(4S/π)다.
diameter = sqrt(4 * area / pi);
if nargin < 3
    length_scale = diameter;
end
G = props.k_cv * area / min(length_scale, 5 * diameter);
end

function [Phi, rho_c, T_c] = port(props, G, mdot, T_node, p, u_inside)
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
n = numel(z);
previous = inf;
for iteration = 1:60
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

function y = smooth_blend(y1, y2, x1, x2, x)
% simscape.function.blend: x ≤ x1이면 y1, x ≥ x2이면 y2, 사이는 3u² − 2u³ 가중.
if x <= x1
    y = y1;
elseif x >= x2
    y = y2;
else
    u = (x - x1) / (x2 - x1);
    w = 3 * u^2 - 2 * u^3;
    y = (1 - w) * y1 + w * y2;
end
end

function f = haaland(Re, relative_roughness)
f = 1 / (-1.8 * log10(6.9 / Re + (relative_roughness / 3.7)^1.11))^2;
end

function loss = friction(pipe, mdot, rho, mu, effective_length)
% 관 벽 마찰 손실 (pipe_friction.ssc).
Re = abs(mdot) * pipe.D / (pipe.S * mu);
f = haaland(max(Re, 1), pipe.e / pipe.D);
laminar = mdot * mu * 64 * effective_length / (2 * rho * pipe.D^2 * pipe.S);
turbulent = mdot * abs(mdot) * f * effective_length / (2 * rho * pipe.D * pipe.S^2);
loss = smooth_blend(laminar, turbulent, 2000, 4000, Re);
end

function Q = convection(pipe, mdot, T_in, T_wall, mu, k, Pr)
% 한 방향 흐름의 벽 대류 (pipe_convection.ssc).
Re = mdot * pipe.D / (pipe.S * mu);
Re_abs = abs(Re);
Re_limited = max(Re_abs, 1000);
f = haaland(Re_limited, pipe.e / pipe.D);
denominator = max(1 + 12.7 * sqrt(f / 8) * (Pr^(2 / 3) - 1), 1e-6);
Nu_tur = f / 8 * (Re_limited - 1000) * Pr / denominator;
Nu = smooth_blend(3.66, Nu_tur, 2000, 4000, Re_abs);
surface = 4 * pipe.S * pipe.L / pipe.D;
if Re_abs > Nu * surface / pipe.S / Pr / 30
    NTU = Nu * surface / Re_abs / pipe.S / Pr;
else
    NTU = 30;
end
Q = Re * pipe.S / pipe.D * Pr * k * (T_wall - T_in) * (1 - exp(-NTU));
end

function Q = wall_heat(props, pipe, mA, mB, TA, TB, TH, pI, TI)
% 벽에서 관 액체로 가는 열 Q_conv + Q_cond (pipe.ssc).
mu_I = props.mu(TI, pI);
k_I = props.k(TI, pI);
Pr_I = props.Pr(TI, pI);
m_avg = (mA - mB) / 2;
Re_avg = m_avg * pipe.D / (pipe.S * mu_I);
Q_AB = convection(pipe, m_avg, TA, TH, (props.mu(TA, pI) + mu_I) / 2, (props.k(TA, pI) + k_I) / 2, (props.Pr(TA, pI) + Pr_I) / 2);
Q_BA = convection(pipe, -m_avg, TB, TH, (props.mu(TB, pI) + mu_I) / 2, (props.k(TB, pI) + k_I) / 2, (props.Pr(TB, pI) + Pr_I) / 2);
Q_conv = smooth_blend(Q_BA, Q_AB, -20, 20, Re_avg);
Q = Q_conv + k_I * 4 * pipe.S * pipe.L / pipe.D / pipe.D * (TH - TI);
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

function [t, y] = solve_p1(spec, rel_tol)
% 상태 x = [p_1, T_1, p_2, T_2, ṁ_A2, ṁ_B2, T_m] (관 1, 관 2 (관성), 열 질량).
% 대수 z = [ṁ_A1, T_n0, T_n1, T_n2, T_H2]. 관 1의 B 유량은 n1 질량 보존으로 −ṁ_A2이고,
% n1 압력은 관 1의 B 마찰 식에서 바로 나온다. n2와 n3 (유량 센서 양쪽)은 같은 절점이다.
props = fluid_properties(spec.fluid);
p = spec.p;
pipe1 = struct('L', p.L1, 'S', p.S1, 'D', p.D1, 'La', p.La1, 'e', p.e1);
pipe2 = struct('L', p.L2, 'S', p.S2, 'D', p.D2, 'La', p.La2, 'e', p.e2);
G1 = conductance(props, p.S1, p.L1 / 2);
G2 = conductance(props, p.S2, p.L2 / 2);
G_in = conductance(props, p.S1);
G_out = conductance(props, p.S2);
u_in = props.u(p.T_in, p.p_in);
V1 = p.S1 * p.L1;
V2 = p.S2 * p.L2;
signal = @(t) spec.inputs(1, 1) * sin(2 * pi * spec.inputs(1, 3) * t + spec.inputs(1, 4)) + spec.inputs(1, 2);
persistent_z = [0; p.T_in; p.T10; p.T20; p.T20];

    function [F, out] = algebra(z, x, t)
        mA1 = z(1); T0 = z(2); T1 = z(3); T2 = z(4); TH2 = z(5);
        p1I = x(1); T1I = x(2); p2I = x(3); T2I = x(4); mA2 = x(5); mB2 = x(6); Tm = x(7);
        mB1 = -mA2;
        p_out = signal(t);
        u_out = props.u(p.T_out, p_out);
        rho1 = props.rho(T1I, p1I);
        mu1 = props.mu(T1I, p1I);
        u1 = props.u(T1I, p1I);
        u2 = props.u(T2I, p2I);
        p_n1 = p1I + friction(pipe1, mB1, rho1, mu1, (p.L1 + p.La1) / 2);
        Phi_res = port(props, G_in, -mA1, T0, p.p_in, u_in);
        Phi_1A = port(props, G1, mA1, T0, p.p_in, u1);
        Phi_1B = port(props, G1, mB1, T1, p_n1, u1);
        Phi_2A = port(props, G2, mA2, T1, p_n1, u2);
        Phi_2B = port(props, G2, mB2, T2, p_out, u2);
        Phi_out = port(props, G_out, -mB2, T2, p_out, u_out);
        Q1 = wall_heat(props, pipe1, mA1, mB1, T0, T1, Tm, p1I, T1I);
        Q2 = wall_heat(props, pipe2, mA2, mB2, T1, T2, TH2, p2I, T2I);
        F = [
            (p.p_in - p1I - friction(pipe1, mA1, rho1, mu1, (p.L1 + p.La1) / 2)) / 1e5
            (Phi_res + Phi_1A) / 1e4
            (Phi_1B + Phi_2A) / 1e4
            (Phi_2B + Phi_out) / 1e4
            Q2 / 1e2
            ];
        out.p_n1 = p_n1;
        out.p_out = p_out;
        out.mass1 = mA1 + mB1;
        out.energy1 = Phi_1A + Phi_1B + Q1;
        out.Q1 = Q1;
        out.Phi2A = Phi_2A;
        out.Phi2B = Phi_2B;
        out.Phi_out = Phi_out;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z);
        [~, out] = algebra(persistent_z, x, t);
        [dp1, dT1] = chamber_rates(props, V1, x(1), x(2), out.mass1, out.energy1);
        % 관 2: 관성 압력 I = p_port − p_I − Δp, dṁ/dt = I 2S/L, 운동 에너지 변화율 Ė_k.
        p2I = x(3);
        T2I = x(4);
        mA2 = x(5);
        mB2 = x(6);
        rho2 = props.rho(T2I, p2I);
        mu2 = props.mu(T2I, p2I);
        half = (p.L2 + p.La2) / 2;
        IA = out.p_n1 - p2I - friction(pipe2, mA2, rho2, mu2, half);
        IB = out.p_out - p2I - friction(pipe2, mB2, rho2, mu2, half);
        KE = (mA2^2 + mB2^2) * p.L2 / 4 / p.S2 / rho2;
        dKE = (mA2 * IA + mB2 * IB) / rho2 - KE * (mA2 + mB2) / (rho2 * V2);
        [dp2, dT2] = chamber_rates(props, V2, p2I, T2I, mA2 + mB2, out.Phi2A + out.Phi2B - dKE);
        dx = [dp1; dT1; dp2; dT2; IA * 2 * p.S2 / p.L2; IB * 2 * p.S2 / p.L2; -out.Q1 / (p.m_th * p.c_th)];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-6; 1e-11; 1e-13; 1e-13; 1e-11]);
[t, X] = ode89(@rhs, times, [p.p10; p.T10; p.p20; p.T20; 0; 0; p.Tm0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z);
    [~, out] = algebra(persistent_z, X(i, :)', t(i));
    z = persistent_z;
    y(i, :) = [-X(i, 6), out.Phi_out, out.p_n1, z(3), out.p_out, z(4)];
end
end

function Phi = restriction(props, G, S_port, S, Cd, Re_c, m, TA, TB, pA, pB, u_r)
% 고정 국부 조임 (pressure recovery 있음)의 두 포트 에너지 유량과 유량 법칙 잔차 [Φ_A; Φ_B; 잔차/1e5].
% ρ̄, ν̄는 두 포트 풍상 온도의 평균이다 (thermal_liquid_basic_reference.m과 같다).
[Phi_A, rho_A, T_cA] = port(props, G, m, TA, pA, u_r);
[Phi_B, rho_B, T_cB] = port(props, G, -m, TB, pB, u_r);
rho_r = (rho_A + rho_B) / 2;
nu_bar = (props.nu(T_cA, pA) + props.nu(T_cB, pB)) / 2;
r = S / S_port;
lambda = (sqrt(1 - r^2 * (1 - Cd^2)) - Cd * r) / (sqrt(1 - r^2 * (1 - Cd^2)) + Cd * r);
loss = (1 - r^2) * lambda / 2;
v = m / (Cd * rho_r * S);
v_c = Re_c * sqrt(pi / (4 * S)) / Cd * nu_bar;
Phi = [Phi_A; Phi_B; (pA - pB - loss * rho_r * v * sqrt(v^2 + v_c^2)) / 1e5];
end

function [t, y] = solve_c1(spec, rel_tol)
% 상태 x = [p_1, T_1, x_c, v, x_s, T_m, p_2, T_2, ω, φ]: 병진 변환기 (압력, 온도, 변위), 질량 속도, 스프링 변형
% (= 운동 센서 위치), 열 질량 온도, 회전 변환기 (압력, 온도), 축 각속도, 축 각도 (회전 운동 센서). 회전 변환기의 각도는 입력 u2다.
% 대수 z = [ṁ_r1, ṁ_r2, T_n0, T_n1, T_n2, u_r1, u_r2]. n1 압력 = p_1, n2 압력 = p_2 (변환기 포트).
props = fluid_properties(spec.fluid);
p = spec.p;
G_port = conductance(props, p.S_port);
G_1 = conductance(props, p.S);
Re_c = 150;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
u_start = props.u(p.T_in, 2e5);
persistent_z = [0; 0; p.T_in; p.T10; p.T20; u_start; u_start];
gain_1 = p.S;
gain_2 = -p.D;
p_atm = spec.fluid.p_atm;

    function [F, out] = algebra(z, x, t)
        m1 = z(1); m2 = z(2); T0 = z(3); Tn1 = z(4); Tn2 = z(5); u_r1 = z(6); u_r2 = z(7);
        p1 = x(1); T1 = x(2); p2 = x(7); T2 = x(8);
        p0 = signal(1, t);
        u_res = props.u(p.T_in, p0);
        u1 = props.u(T1, p1);
        u2 = props.u(T2, p2);
        Phi_res = port(props, G_port, -m1, T0, p0, u_res);
        r1 = restriction(props, G_port, p.S_port, p.S_r1, p.Cd, Re_c, m1, T0, Tn1, p0, p1, u_r1);
        r2 = restriction(props, G_port, p.S_port, p.S_r2, p.Cd, Re_c, m2, Tn1, Tn2, p1, p2, u_r2);
        Phi_c1 = port(props, G_1, m1 - m2, Tn1, p1, u1);
        Phi_c2 = port(props, G_port, m2, Tn2, p2, u2);
        F = [
            r1(3)
            r2(3)
            (Phi_res + r1(1)) / 1e4
            (r1(2) + Phi_c1 + r2(1)) / 1e4
            (r2(2) + Phi_c2) / 1e4
            (r1(1) + r1(2)) / 1e4
            (r2(1) + r2(2)) / 1e4
            ];
        out.Phi_c1 = Phi_c1;
        out.Phi_c2 = Phi_c2;
        out.m_c1 = m1 - m2;
        out.m_c2 = m2;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z);
        [~, out] = algebra(persistent_z, x, t);
        p1 = x(1); T1 = x(2); xc = x(3); v = x(4); xs = x(5); Tm = x(6); p2 = x(7); T2 = x(8); w = x(9);
        % 병진 변환기: V = V_dead + S x, dV/dt = S v. 열 Q = (T_m − T_1)/R.
        Q = (Tm - T1) / p.R_th;
        V1 = p.V1 + gain_1 * xc;
        dV1 = gain_1 * v;
        rho1 = props.rho(T1, p1);
        h1 = props.u(T1, p1) + p1 / rho1;
        [dp1, dT1] = chamber_rates(props, V1, p1, T1, out.m_c1 - rho1 * dV1, out.Phi_c1 + Q - rho1 * h1 * dV1);
        % 질량: R에서 C로 흐르는 힘 f = S (p_atm − p_1). m dv/dt = −f − k x_s − c v.
        force = gain_1 * (p_atm - p1);
        dv = (-force - p.k * xs - p.c * v) / p.m;
        % 회전 변환기 (음 방향): V = V_dead − D θ(t), dV/dt = −D ω, 토크 τ = −D (p_env − p_2). 단열.
        V2 = p.V2 + gain_2 * signal(2, t);
        dV2 = gain_2 * w;
        rho2 = props.rho(T2, p2);
        h2 = props.u(T2, p2) + p2 / rho2;
        [dp2, dT2] = chamber_rates(props, V2, p2, T2, out.m_c2 - rho2 * dV2, out.Phi_c2 - rho2 * h2 * dV2);
        torque = gain_2 * (p.p_env - p2);
        dw = (-torque - p.cr * w) / p.J;
        dx = [dp1; dT1; v; dv; v; -Q / (p.m_th * p.c_th); dp2; dT2; dw; w];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-13; 1e-13; 1e-13; 1e-11; 1e-6; 1e-11; 1e-13; 1e-13]);
[t, X] = ode89(@rhs, times, [p.p10; p.T10; p.x0; 0; 0; p.Tm0; p.p20; p.T20; 0; 0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z);
    z = persistent_z;
    y(i, :) = [X(i, 1), z(4), X(i, 4), X(i, 5), X(i, 7), z(5), X(i, 9), X(i, 10)];
end
end
