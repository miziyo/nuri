function gas_pipe_reference(output_folder, names, rel_tol)
% 작업 059d: 기체 관과 기계 변환기 시험 모델의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: gas_pipe_reference() -> benchmarks/data/reference_gas_pipe_<이름>.csv
% 식은 Nuri 코드와 따로, Simscape 블록 설명의 꼴로 손으로 세웠다.
% - 완전 기체, 포트 대류, 국부 조임, 체적 식은 gas_basic_reference.m과 같은 꼴이다.
% - 관 포트: 미지수는 ṁ (관성이면 관성 압력 I)와 막힘 압력 p_ch 두 개다. 포트 압력 p_X는 이음 식에서 바로 구한다:
%   p_X = p_I + I + blend(Δp_un, Δp_ch, 0.99 |Δp_ch|, |Δp_ch|, −Δp_un), Δp_un = p_node − p_I − I, Δp_ch = p_ch − p_I − I.
%   단열 온도 T_XI는 h(T) + (ṁ Z R T/(S p_X))²/2 = ht_I의 양의 근이다.
%   잔차는 운동량 (Δp = δv⁺ ṁ/S + Δp_f(ṁ))과 막힘 (Δp_ch = δv⁺ min(ṁ, 0)/S + Δp_f(ṁ_ch)), ṁ_ch = −ρ(T_XI, p_ch) a(T_XI) S.
% - 관 마찰과 벽 대류는 Simscape pipe_friction, pipe_convection의 식을 그대로 옮겼다 (μ, k, Pr은 상수).
% - 대수 미지수는 매 상태 미분 계산에서 유한 차분 야코비안 뉴턴 (되돌림 걸음)으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'GP1', 'GC1'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
for k = 1:numel(names)
    spec = gas_pipe_models(names{k});
    switch names{k}
        case 'GP1'
            [t, y] = solve_gp1(spec, rel_tol);
        case 'GC1'
            [t, y] = solve_gc1(spec, rel_tol);
    end
    file_id = fopen(fullfile(output_folder, ['reference_gas_pipe_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function g = default_air()
% Simscape 기체 영역의 기본 공기 (완전 기체).
g = struct('R', 287, 'Z', 1, 'T_ref', 293.15, 'h_ref', 420e3, 'cp', 1000, 'mu', 18e-6, 'k', 0.026, ...
    'T_atm', 293.15, 'p_atm', 101325, 'Mach_rev', 1e-3);
g.ZR = g.Z * g.R;
g.cv = g.cp - g.ZR;
g.h0 = g.h_ref - g.cp * g.T_ref;
g.Pr = g.cp * g.mu / g.k;
g.rho = @(T, p) p ./ (g.ZR * T);
g.h = @(T) g.h0 + g.cp * T;
g.a = @(T) sqrt(g.cp / g.cv * g.ZR * T);
end

function Phi = port_energy(g, S, p, T_node, mdot, ht_inside)
% 포트로 들어가는 질량 유량 ṁ의 에너지 유량 (닫힌 꼴).
rho = g.rho(T_node, p);
ht_in = g.h(T_node) + (mdot / (S * rho))^2 / 2;
m_rev = g.Mach_rev * rho * g.a(T_node) * S;
M = sqrt(mdot^2 + m_rev^2);
Phi = (M + mdot) / 2 * ht_in - (M - mdot) / 2 * ht_inside;
end

function T = total_enthalpy_temperature(g, ht, mdot, S, p)
% h(T) + (ṁ Z R T/(S p))²/2 = ht의 양의 근: c_p T + c T² = ht − h0, c = (ṁ Z R/(S p))²/2.
c = (mdot * g.ZR / (S * p))^2 / 2;
rhs = ht - g.h0;
T = 2 * rhs / (g.cp + sqrt(g.cp^2 + 4 * c * rhs));
end

function value = blend(y1, y2, x1, x2, x)
% Simscape blend: 3u² − 2u³ 이음.
if x <= x1
    value = y1;
elseif x >= x2
    value = y2;
else
    u = (x - x1) / (x2 - x1);
    w = 3 * u^2 - 2 * u^3;
    value = (1 - w) * y1 + w * y2;
end
end

function [F_momentum, F_recovery, mdot] = restriction(g, S_R, S, Cd, B_lam, p_A, p_B, v, p_R, ht)
% 국부 조임의 운동량 식과 압력 회복 식 [Pa]과 질량 유량 (gas_basic_reference.m과 같다).
T_R = (ht - v^2 / 2 - g.h0) / g.cp;
rho_R = g.rho(T_R, p_R);
a_R = g.a(T_R);
mdot = Cd * rho_R * v * S_R;
T_A = total_enthalpy_temperature(g, ht, mdot, Cd * S, p_A);
T_B = total_enthalpy_temperature(g, ht, mdot, Cd * S, p_B);
ratio_A = rho_R / g.rho(T_A, p_A);
ratio_B = rho_R / g.rho(T_B, p_B);
r = S_R / S;
K_AB = (1 + r) * (1 - ratio_A * r) - 2 * r * (1 - ratio_B * r);
K_BA = (1 + r) * (1 - ratio_B * r) - 2 * r * (1 - ratio_A * r);
Dp_lam = (p_A + p_B) / 2 * (1 - B_lam);
laminar = (1 - r)^2 * 2 * Dp_lam / rho_R;
Dp_unchoked = p_A - p_B;
if v > 0
    K_v = sqrt((K_AB * v)^2 + laminar);
    Dp_choked = rho_R * sqrt((K_AB * a_R)^2 + laminar) * a_R / 2;
    Dp = blend(Dp_unchoked, Dp_choked, 0.98 * Dp_choked, Dp_choked, Dp_unchoked);
    Dp_in_R = rho_R * v^2 * (1 + r) * (1 - ratio_A * r) / 2;
elseif v < 0
    K_v = sqrt((K_BA * v)^2 + laminar);
    Dp_choked = rho_R * sqrt((K_BA * a_R)^2 + laminar) * a_R / 2;
    Dp = -blend(-Dp_unchoked, Dp_choked, 0.98 * Dp_choked, Dp_choked, -Dp_unchoked);
    Dp_in_R = rho_R * v^2 * (1 + r) * (1 - ratio_B * r) / 2;
else
    K_v = sqrt(laminar);
    Dp = Dp_unchoked;
    Dp_in_R = 0;
end
p_in = blend(p_B, p_A, -Dp_lam, Dp_lam, Dp_unchoked);
F_momentum = Dp - rho_R * K_v * v / 2;
F_recovery = Dp_in_R - (p_in - p_R);
end

function loss = pipe_friction(pipe, g, mdot, rho, effective_length)
% Simscape pipe_friction: Haaland 난류와 층류의 3차 이음.
Re = abs(mdot) * pipe.D / (pipe.S * g.mu);
Re_limited = max(Re, 1);
f = 1 / (-1.8 * log10(6.9 / Re_limited + (pipe.e / pipe.D / 3.7)^1.11))^2;
laminar = mdot * g.mu * 64 * effective_length / (2 * rho * pipe.D^2 * pipe.S);
turbulent = mdot * abs(mdot) * f * effective_length / (2 * rho * pipe.D * pipe.S^2);
loss = blend(laminar, turbulent, 2000, 4000, Re);
end

function Q = pipe_convection(pipe, g, mdot, T_in, T_wall)
% Simscape pipe_convection: Gnielinski, Nusselt 이음, NTU 30 상한.
Re = mdot * pipe.D / (pipe.S * g.mu);
Re_abs = abs(Re);
if Re_abs > 1000
    Re_limited = Re_abs;
else
    Re_limited = 1000;
end
f = 1 / (-1.8 * log10(6.9 / Re_limited + (pipe.e / pipe.D / 3.7)^1.11))^2;
denominator = 1 + 12.7 * sqrt(f / 8) * (g.Pr^(2 / 3) - 1);
if denominator < 1e-6
    denominator = 1e-6;
end
Nu_tur = f / 8 * (Re_limited - 1000) * g.Pr / denominator;
Nu = blend(3.66, Nu_tur, 2000, 4000, Re_abs);
surface = 4 * pipe.S * pipe.L / pipe.D;
if Re_abs > Nu * surface / pipe.S / g.Pr / 30
    NTU = Nu * surface / Re_abs / pipe.S / g.Pr;
else
    NTU = 30;
end
Q = Re * pipe.S / pipe.D * g.Pr * g.k * (T_wall - T_in) * (1 - exp(-NTU));
end

function Q = pipe_heat(pipe, g, m_A, m_B, T_A, T_B, T_H, T_I)
% 벽 열전달: 두 방향 대류의 이음과 전도.
m_avg = (m_A - m_B) / 2;
Re_avg = m_avg * pipe.D / (pipe.S * g.mu);
Q_AB = pipe_convection(pipe, g, m_avg, T_A, T_H);
Q_BA = pipe_convection(pipe, g, -m_avg, T_B, T_H);
Q_conv = blend(Q_BA, Q_AB, -20, 20, Re_avg);
Q_cond = g.k * 4 * pipe.S * pipe.L / pipe.D / pipe.D * (T_H - T_I);
Q = Q_conv + Q_cond;
end

function [F_momentum, F_choke, p_X, T_X] = pipe_port(pipe, g, p_node, mdot, p_ch, inertia, p_I, T_I)
% 관 포트 하나의 운동량·막힘 잔차 [Pa]와 포트 압력, 단열 온도.
rho_I = g.rho(T_I, p_I);
ht_I = g.h(T_I) + (mdot / (pipe.S * rho_I))^2 / 2;
Dp_unchoked = p_node - p_I - inertia;
Dp_choked = p_ch - p_I - inertia;
Dp = blend(Dp_unchoked, Dp_choked, 0.99 * abs(Dp_choked), abs(Dp_choked), -Dp_unchoked);
p_X = p_I + inertia + Dp;
T_X = total_enthalpy_temperature(g, ht_I, mdot, pipe.S, p_X);
dv = (1 / rho_I - 1 / g.rho(T_X, p_X)) * mdot / pipe.S;
dv_positive = max(dv, 0);
L_eff = (pipe.L + pipe.La) / 2;
F_momentum = Dp - (dv_positive * mdot / pipe.S + pipe_friction(pipe, g, mdot, rho_I, L_eff));
m_ch = -g.rho(T_X, p_ch) * g.a(T_X) * pipe.S;
F_choke = Dp_choked - (dv_positive * min(mdot, 0) / pipe.S + pipe_friction(pipe, g, m_ch, rho_I, L_eff));
end

function z = newton(residual, z, typical)
% 유한 차분 야코비안 뉴턴. 잔차 노름이 줄지 않으면 걸음을 반으로 줄인다.
n = numel(z);
F = residual(z);
previous = inf;
for iteration = 1:200
    J = zeros(n);
    for k = 1:n
        h = 1e-7 * max(typical(k), abs(z(k)));
        zp = z;
        zp(k) = zp(k) + h;
        zm = z;
        zm(k) = zm(k) - h;
        J(:, k) = (residual(zp) - residual(zm)) / (2 * h);
    end
    step = J \ F;
    scale = 1;
    for halving = 1:30
        candidate = z - scale * step;
        F_candidate = residual(candidate);
        if all(isfinite(F_candidate)) && norm(F_candidate) <= (1 - 1e-4 * scale) * norm(F) || norm(F) < 1e-12
            break
        end
        scale = scale / 2;
    end
    z = candidate;
    F = F_candidate;
    size_ratio = max(abs(scale * step) ./ max(typical, abs(z)));
    if size_ratio <= 1e-15 || (size_ratio < 1e-11 && size_ratio >= previous)
        return
    end
    previous = size_ratio;
end
error('gas_pipe_reference:newton', 'Newton did not converge');
end

function [dp_dt, dT_dt] = chamber_rates(g, V, p, T, mass_in, energy_in)
% m = p V/(Z R T), U = m (h(T) − Z R T).
% dm/dt = V/(Z R) (ṗ/T − p Ṫ/T²) = Σṁ, dU/dt = (h − Z R T) dm/dt + m (c_p − Z R) Ṫ = ΣΦ + Q.
m = p * V / (g.ZR * T);
u = g.h(T) - g.ZR * T;
dT_dt = (energy_in - u * mass_in) / (m * g.cv);
dp_dt = (mass_in * g.ZR / V + p * dT_dt / T^2) * T;
end

function [t, y] = solve_gp1(spec, rel_tol)
% 상태 x = [p_I1, T_I1, T_m, p_I2, T_I2, ṁ_A2, ṁ_B2]. 관 2는 관성이 있어 포트 유량이 상태다.
% 대수 z = [ṁ_A1, p_chA1, p_chB1, I_A2, I_B2, p_chA2, p_chB2, p_n1, T_n0, T_n1, T_n2, T_H1, T_H2].
% n1 질량: ṁ_B1 = −ṁ_A2. n2 = n4 = n3 (센서는 압력, 온도, 유량을 그대로 넘긴다), 압력 p_atm.
g = default_air();
p = spec.p;
pipe1 = struct('L', p.L1, 'S', p.S1, 'D', p.D1, 'La', p.La1, 'e', p.e1);
pipe2 = struct('L', p.L2, 'S', p.S2, 'D', p.D2, 'La', p.La2, 'e', p.e2);
V1 = p.S1 * p.L1;
V2 = p.S2 * p.L2;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
reservoir_ht = @(T, S, pressure, mdot) g.h(T) + (mdot / (S * g.rho(T, pressure)))^2 / 2;
ht_in = @(pipe, T_I, p_I, mdot) g.h(T_I) + (mdot / (pipe.S * g.rho(T_I, p_I)))^2 / 2;
persistent_z = [0; 1e5; 1e5; 0; 0; 0.7e5; 0.7e5; 1.5e5; 320; 300; 300; 300; 300];
typical = [1e-3; 1e4; 1e4; 1e2; 1e2; 1e4; 1e4; 1e4; 1; 1; 1; 1; 1];

    function [F, out] = algebra(z, x, t)
        mA1 = z(1); pchA1 = z(2); pchB1 = z(3); IA2 = z(4); IB2 = z(5); pchA2 = z(6); pchB2 = z(7);
        pn1 = z(8); Tn0 = z(9); Tn1 = z(10); Tn2 = z(11); TH1 = z(12); TH2 = z(13);
        pI1 = x(1); TI1 = x(2); Tm = x(3); pI2 = x(4); TI2 = x(5); mA2 = x(6); mB2 = x(7);
        mB1 = -mA2;
        p0 = signal(1, t);
        [FmA1, FcA1] = pipe_port(pipe1, g, p0, mA1, pchA1, 0, pI1, TI1);
        [FmB1, FcB1] = pipe_port(pipe1, g, pn1, mB1, pchB1, 0, pI1, TI1);
        [FmA2, FcA2] = pipe_port(pipe2, g, pn1, mA2, pchA2, IA2, pI2, TI2);
        [FmB2, FcB2] = pipe_port(pipe2, g, g.p_atm, mB2, pchB2, IB2, pI2, TI2);
        % 포트 에너지 유량.
        Phi_res = port_energy(g, p.S1, p0, Tn0, -mA1, reservoir_ht(p.T_in, p.S1, p0, -mA1));
        Phi_A1 = port_energy(g, p.S1, p0, Tn0, mA1, ht_in(pipe1, TI1, pI1, mA1));
        Phi_B1 = port_energy(g, p.S1, pn1, Tn1, mB1, ht_in(pipe1, TI1, pI1, mB1));
        Phi_A2 = port_energy(g, p.S2, pn1, Tn1, mA2, ht_in(pipe2, TI2, pI2, mA2));
        Phi_B2 = port_energy(g, p.S2, g.p_atm, Tn2, mB2, ht_in(pipe2, TI2, pI2, mB2));
        Phi_out = port_energy(g, p.S2, g.p_atm, Tn2, -mB2, reservoir_ht(293.15, p.S2, g.p_atm, -mB2));
        % 벽 열.
        Q1 = pipe_heat(pipe1, g, mA1, mB1, Tn0, Tn1, TH1, TI1);
        Q2 = pipe_heat(pipe2, g, mA2, mB2, Tn1, Tn2, TH2, TI2);
        F = [
            FmA1 / 1e4
            FcA1 / 1e4
            FmB1 / 1e4
            FcB1 / 1e4
            FmA2 / 1e4
            FcA2 / 1e4
            FmB2 / 1e4
            FcB2 / 1e4
            (Phi_res + Phi_A1) / 1e3
            (Phi_B1 + Phi_A2) / 1e3
            (Phi_B2 + Phi_out) / 1e3
            (Q1 - (Tm - TH1) / p.R_th) / 1e2
            Q2 / 1e2
            ];
        out.mB1 = mB1;
        out.mass1 = mA1 + mB1;
        out.energy1 = Phi_A1 + Phi_B1 + Q1;
        out.mass2 = mA2 + mB2;
        out.energy2 = Phi_A2 + Phi_B2;
        out.Q1 = Q1;
        out.Phi_B2 = Phi_B2;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z, typical);
        z = persistent_z;
        [~, out] = algebra(z, x, t);
        [dp1, dT1] = chamber_rates(g, V1, x(1), x(2), out.mass1, out.energy1);
        dTm = -out.Q1 / (p.m_th * p.c_th);
        % 관 2의 관성: dṁ/dt = (2 S/L) I, 운동 에너지 변화율 Ė_k를 에너지 식에서 뺀다.
        mA2 = x(6); mB2 = x(7);
        IA2 = z(4); IB2 = z(5);
        rho2 = g.rho(x(5), x(4));
        KE = (mA2^2 + mB2^2) * p.L2 / (4 * p.S2 * rho2);
        dKE = (mA2 * IA2 + mB2 * IB2) / rho2 - KE * (mA2 + mB2) / (rho2 * V2);
        [dp2, dT2] = chamber_rates(g, V2, x(4), x(5), out.mass2, out.energy2 - dKE);
        dx = [dp1; dT1; dTm; dp2; dT2; 2 * p.S2 / p.L2 * IA2; 2 * p.S2 / p.L2 * IB2];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-11; 1e-6; 1e-11; 1e-15; 1e-15]);
[t, X] = ode89(@rhs, times, [p.p10; p.T10; p.Tm0; p.p20; p.T20; 0; 0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z, typical);
    z = persistent_z;
    [~, out] = algebra(z, X(i, :)', t(i));
    mB2 = X(i, 7);
    Tn2 = z(11);
    mach = min(abs(mB2) / (g.rho(Tn2, g.p_atm) * g.a(Tn2) * p.S2), 1);
    y(i, :) = [-mB2, -out.Phi_B2, z(8), z(10), g.p_atm, Tn2, mach];
end
end

function [t, y] = solve_gc1(spec, rel_tol)
% 상태 x = [p_1, T_1, x_c, v, x_s, T_m, p_2, T_2, ω, φ]: 병진 변환기 (압력, 온도, 변위), 질량 속도, 스프링 변형
% (= 운동 센서 위치), 열 질량 온도, 회전 변환기 (압력, 온도), 축 각속도, 축 각도 (회전 운동 센서). 회전 변환기의 각도는 입력 u2다.
% 대수 z = [v_r1, p_R1, ht_r1, v_r2, p_R2, ht_r2, T_n0, T_n1, T_n2]. n1 압력 = p_1, n2 압력 = p_2 (변환기 포트).
g = default_air();
p = spec.p;
Cd = 0.64;
B_lam = 0.999;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
reservoir_ht = @(T, S, pressure, mdot) g.h(T) + (mdot / (S * g.rho(T, pressure)))^2 / 2;
h_start = g.h(p.T_in);
persistent_z = [100; 2e5; h_start; 100; 2e5; h_start; p.T_in; p.T10; p.T20];
typical = [1; 1e4; 1e4; 1; 1e4; 1e4; 1; 1; 1];
gain_1 = p.S;
gain_2 = -p.D;

    function [F, out] = algebra(z, x, t)
        v1 = z(1); pR1 = z(2); ht1 = z(3); v2 = z(4); pR2 = z(5); ht2 = z(6); Tn0 = z(7); Tn1 = z(8); Tn2 = z(9);
        p1 = x(1); T1 = x(2); p2 = x(7); T2 = x(8);
        p0 = signal(1, t);
        [Fm1, Fr1, m1] = restriction(g, p.S_r1, p.S_port, Cd, B_lam, p0, p1, v1, pR1, ht1);
        [Fm2, Fr2, m2] = restriction(g, p.S_r2, p.S_port, Cd, B_lam, p1, p2, v2, pR2, ht2);
        Phi_res = port_energy(g, p.S_port, p0, Tn0, -m1, reservoir_ht(p.T_in, p.S_port, p0, -m1));
        Phi_r1A = port_energy(g, p.S_port, p0, Tn0, m1, ht1);
        Phi_r1B = port_energy(g, p.S_port, p1, Tn1, -m1, ht1);
        Phi_r2A = port_energy(g, p.S_port, p1, Tn1, m2, ht2);
        Phi_r2B = port_energy(g, p.S_port, p2, Tn2, -m2, ht2);
        rho1 = g.rho(T1, p1);
        rho2 = g.rho(T2, p2);
        m_c1 = m1 - m2;
        Phi_c1 = port_energy(g, p.S_A1, p1, Tn1, m_c1, g.h(T1) + (m_c1 / (p.S_A1 * rho1))^2 / 2);
        Phi_c2 = port_energy(g, p.S_A2, p2, Tn2, m2, g.h(T2) + (m2 / (p.S_A2 * rho2))^2 / 2);
        F = [
            Fm1 / 1e5
            Fr1 / 1e5
            (Phi_r1A + Phi_r1B) / 1e2
            Fm2 / 1e5
            Fr2 / 1e5
            (Phi_r2A + Phi_r2B) / 1e2
            (Phi_res + Phi_r1A) / 1e2
            (Phi_r1B + Phi_c1 + Phi_r2A) / 1e2
            (Phi_r2B + Phi_c2) / 1e2
            ];
        out.Phi_c1 = Phi_c1;
        out.Phi_c2 = Phi_c2;
        out.m_c1 = m_c1;
        out.m_c2 = m2;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z, typical);
        [~, out] = algebra(persistent_z, x, t);
        p1 = x(1); T1 = x(2); xc = x(3); v = x(4); xs = x(5); Tm = x(6); p2 = x(7); T2 = x(8); w = x(9);
        % 병진 변환기: V = V_dead + S x, dV/dt = S v. 열 Q = (T_m − T_1)/R.
        Q = (Tm - T1) / p.R_th;
        V1 = p.V1 + gain_1 * xc;
        dV1 = gain_1 * v;
        rho1 = g.rho(T1, p1);
        [dp1, dT1] = chamber_rates(g, V1, p1, T1, out.m_c1 - rho1 * dV1, out.Phi_c1 + Q - rho1 * g.h(T1) * dV1);
        % 질량: R에서 C로 흐르는 힘 f = S (p_atm − p_1). m dv/dt = −f − k x_s − c v.
        force = gain_1 * (g.p_atm - p1);
        dv = (-force - p.k * xs - p.c * v) / p.m;
        % 회전 변환기 (음 방향): V = V_dead − D θ(t), dV/dt = −D ω, 토크 τ = −D (p_env − p_2). 단열.
        V2 = p.V2 + gain_2 * signal(2, t);
        dV2 = gain_2 * w;
        rho2 = g.rho(T2, p2);
        [dp2, dT2] = chamber_rates(g, V2, p2, T2, out.m_c2 - rho2 * dV2, out.Phi_c2 - rho2 * g.h(T2) * dV2);
        torque = gain_2 * (p.p_env - p2);
        dw = (-torque - p.cr * w) / p.J;
        dx = [dp1; dT1; v; dv; v; -Q / (p.m_th * p.c_th); dp2; dT2; dw; w];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-13; 1e-13; 1e-13; 1e-11; 1e-6; 1e-11; 1e-13; 1e-13]);
[t, X] = ode89(@rhs, times, [p.p10; p.T10; p.x0; 0; 0; p.Tm0; p.p20; p.T20; 0; 0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z, typical);
    z = persistent_z;
    y(i, :) = [X(i, 1), z(8), X(i, 4), X(i, 5), X(i, 7), z(9), X(i, 9), X(i, 10)];
end
end
