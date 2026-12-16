function gas_basic_reference(output_folder, names, rel_tol)
% 작업 059c: 기체 기본 망 시험 모델의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: gas_basic_reference() -> benchmarks/data/reference_gas_basic_<이름>.csv
% 식은 Nuri 코드와 따로, Simscape 블록 설명의 꼴로 손으로 세웠다.
% - 완전 기체: ρ = p/(Z R T), h = h_ref + c_p (T − T_ref), a = √(c_p/c_v Z R T), c_v = c_p − Z R.
% - 포트 대류: 에너지 유량을 닫힌 꼴로 쓴다. ṁ_rev = Mach_rev ρ a S, M = √(ṁ² + ṁ_rev²),
%   Φ = (M + ṁ)/2 · ht_in − (M − ṁ)/2 · ht_I, ht_in = h(T_node) + (ṁ/(S ρ_node))²/2.
%   나가는 온도 (h(T) + (ṁ/(S ρ(T, p)))²/2 = ht_I)는 T의 2차식의 근으로 구한다.
% - 국부 조임: 속도 식은 앞쪽 꼴 Δp_b = ½ ρ_R v √((K v)² + c²)이고 갈래 (K_AB, K_BA)는 v의 부호로 고른다.
%   조임 온도와 포트 쪽 온도는 전엔탈피 식에서 닫힌 꼴로 구한다.
% - 체적실: m = p V/(Z R T), U = m (h − Z R T)의 시간 미분을 질량·에너지 균형과 같게 둔다.
% - 대수 미지수는 매 상태 미분 계산에서 유한 차분 야코비안 뉴턴 (되돌림 걸음)으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'G1', 'G2'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
for k = 1:numel(names)
    spec = gas_basic_models(names{k});
    switch names{k}
        case 'G1'
            [t, y] = solve_g1(spec, rel_tol);
        case 'G2'
            [t, y] = solve_g2(spec, rel_tol);
    end
    file_id = fopen(fullfile(output_folder, ['reference_gas_basic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function g = gas_model(values)
% 완전 기체 함수 묶음. values는 R, Z, T_ref, h_ref, cp, mu, k, T_atm, p_atm, Mach_rev를 가진다.
g = values;
g.ZR = values.Z * values.R;
g.cv = values.cp - g.ZR;
g.h0 = values.h_ref - values.cp * values.T_ref;
g.rho = @(T, p) p ./ (g.ZR * T);
g.h = @(T) g.h0 + values.cp * T;
g.a = @(T) sqrt(values.cp / g.cv * g.ZR * T);
end

function g = default_air()
g = gas_model(struct('R', 287, 'Z', 1, 'T_ref', 293.15, 'h_ref', 420e3, 'cp', 1000, 'mu', 18e-6, 'k', 0.026, ...
    'T_atm', 293.15, 'p_atm', 101325, 'Mach_rev', 1e-3));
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

function [F_momentum, F_recovery, mdot, T_R, rho_R] = restriction(g, S_R, S, Cd, B_lam, p_A, p_B, v, p_R, ht)
% 국부 조임의 운동량 식과 압력 회복 식 [Pa]과 질량 유량.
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
error('gas_basic_reference:newton', 'Newton did not converge');
end

function [dp_dt, dT_dt] = chamber_rates(g, V, p, T, mass_in, energy_in)
% m = p V/(Z R T), U = m (h(T) − Z R T).
% dm/dt = V/(Z R) (ṗ/T − p Ṫ/T²) = Σṁ, dU/dt = (h − Z R T) dm/dt + m (c_p − Z R) Ṫ = ΣΦ + Q.
m = p * V / (g.ZR * T);
u = g.h(T) - g.ZR * T;
dT_dt = (energy_in - u * mass_in) / (m * g.cv);
dp_dt = (mass_in * g.ZR / V + p * dT_dt / T^2) * T;
end

function [t, y] = solve_g1(spec, rel_tol)
g = default_air();
p = spec.p;
S = p.area_port;
Cd = 0.64;
B_lam = 0.999;
K = p.dp_nom / p.mdot_nom^2;
m_lam = 1e-3 * p.mdot_nom;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
% 대기 저장조의 온도는 블록 기본값 293.15 K다 (기본 공기의 T_atm과 같다).
ht_atm = @(mdot) g.h(293.15) + (mdot / (S * g.rho(293.15, g.p_atm)))^2 / 2;
% z = [v, p_R, ht_r, T0, T2, ṁ_b, ht_b, T3, T4].
h300 = g.h(300);
persistent_z = [200; 2e5; h300; 300; 300; 0.01; h300; 300; 300];
typical = [1; 1e4; 1e4; 1; 1; 1e-4; 1e4; 1; 1];

    function [F, out] = algebra(z, x, t)
        v = z(1); p_R = z(2); ht_r = z(3); T0n = z(4); T2n = z(5);
        m_b = z(6); ht_b = z(7); T3n = z(8); T4n = z(9);
        p_ch = x(1); T_ch = x(2);
        p0n = signal(1, t);
        T_res = signal(2, t);
        S_R = min(max(signal(3, t), 1e-10), p.S_max);
        [F_mom, F_rec, m_r] = restriction(g, S_R, S, Cd, B_lam, p0n, p_ch, v, p_R, ht_r);
        % 입력 저장조 (들어오는 유량 −ṁ_r)와 조임 포트 A. Mach 센서는 n0과 n1을 잇는다.
        ht_res = g.h(T_res) + (-m_r / (S * g.rho(T_res, p0n)))^2 / 2;
        Phi_res = port_energy(g, S, p0n, T0n, -m_r, ht_res);
        Phi_rA = port_energy(g, S, p0n, T0n, m_r, ht_r);
        Phi_rB = port_energy(g, S, p_ch, T2n, -m_r, ht_r);
        % 체적실 포트 A (n2), B (n3).
        rho_ch = g.rho(T_ch, p_ch);
        h_ch = g.h(T_ch);
        Phi_cA = port_energy(g, S, p_ch, T2n, m_r, h_ch + (m_r / (S * rho_ch))^2 / 2);
        Phi_cB = port_energy(g, S, p_ch, T3n, -m_b, h_ch + (m_b / (S * rho_ch))^2 / 2);
        % 유동 저항 n3 → n4, 유량 센서 n4 → n5, 대기 저장조 n5.
        Phi_bA = port_energy(g, S, p_ch, T3n, m_b, ht_b);
        Phi_bB = port_energy(g, S, g.p_atm, T4n, -m_b, ht_b);
        Phi_out = port_energy(g, S, g.p_atm, T4n, m_b, ht_atm(m_b));
        F = [
            F_mom / 1e5
            F_rec / 1e5
            (Phi_rA + Phi_rB) / 1e3
            (Phi_res + Phi_rA) / 1e3
            (Phi_rB + Phi_cA) / 1e3
            (p_ch - g.p_atm - K * m_b * sqrt(m_b^2 + m_lam^2)) / 1e5
            (Phi_bA + Phi_bB) / 1e3
            (Phi_cB + Phi_bA) / 1e3
            (Phi_bB + Phi_out) / 1e3
            ];
        out.mass_in = m_r - m_b;
        out.energy_in = Phi_cA + Phi_cB;
        out.m_r = m_r;
        out.p0 = p0n;
        out.Phi_out = Phi_out;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z, typical);
        [~, out] = algebra(persistent_z, x, t);
        Q = (x(3) - x(2)) / p.R_th;
        [dp_dt, dT_dt] = chamber_rates(g, p.V, x(1), x(2), out.mass_in, out.energy_in + Q);
        dTm = -Q / (p.m_th * p.c_th);
        dx = [dp_dt; dT_dt; dTm];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-11]);
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; p.Tm0], options);
y = zeros(numel(t), numel(spec.output_names));
s_offset = 3863.5 - (g.cp * log(293.15) - g.ZR * log(101325));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z, typical);
    [~, out] = algebra(persistent_z, X(i, :)', t(i));
    z = persistent_z;
    T0n = z(4);
    T2n = z(5);
    T4n = z(9);
    m_b = z(6);
    p_ch = X(i, 1);
    mach = min(abs(out.m_r) / (g.rho(T0n, out.p0) * g.a(T0n) * p.S_mach), 1);
    rho2 = g.rho(T2n, p_ch);
    y(i, :) = [mach, m_b, m_b / g.rho(T4n, g.p_atm), out.Phi_out, p_ch, T2n, out.p0 - g.p_atm, ...
        g.h(T2n), rho2, g.cp, g.cp * log(T2n) - g.ZR * log(p_ch) + s_offset, g.mu, g.mu / rho2, g.k, ...
        g.cp * g.mu / g.k];
end
end

function [t, y] = solve_g2(spec, rel_tol)
g = gas_model(spec.gas);
p = spec.p;
S = p.area_port;
Cd = 0.64;
B_lam = 0.999;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
reservoir_ht = @(T, pressure, mdot) g.h(T) + (mdot / (S * g.rho(T, pressure)))^2 / 2;
exponent = g.ZR / g.cp;
% 대기 저장조의 온도는 블록 기본값 293.15 K다 (기체 물성의 T_atm 300 K와 다르다).
T_res_default = 293.15;
rho_std = g.rho(293.15, 101325);
% z = [ht_s, T0, T1, v1, pR1, ht_r1, T2, T3, ṁ_v, ht_v, p4, T4, v2, pR2, ht_r2, T8, T6, ht_m, T7].
h0 = g.h(310);
persistent_z = [h0; 320; 320; 300; 2e5; h0; 310; 310; 2.3e-4; h0; 1.003e5; 310; 50; 1e5; h0; 310; 310; h0; 310];
typical = [1e4; 1; 1; 1; 1e4; 1e4; 1; 1; 1e-6; 1e4; 1e4; 1; 1; 1e4; 1e4; 1; 1; 1e4; 1];

    function [P, Phi_A, Phi_B] = isentropic_source(mdot, ht, p_A, T_A, p_B, T_B)
        % 원천의 포트 에너지 유량과 등엔트로피 일률. 나가는 온도는 2차식의 근이다.
        Phi_A = port_energy(g, S, p_A, T_A, mdot, ht);
        Phi_B = port_energy(g, S, p_B, T_B, -mdot, ht);
        T_outA = total_enthalpy_temperature(g, ht, mdot, S, p_A);
        T_outB = total_enthalpy_temperature(g, ht, mdot, S, p_B);
        if mdot > 0
            T_in = T_outB * (p_A / p_B)^exponent;
            P = mdot * (ht - g.h(T_in) - (mdot / (S * g.rho(T_in, p_A)))^2 / 2);
        elseif mdot < 0
            T_in = T_outA * (p_B / p_A)^exponent;
            P = -mdot * (ht - g.h(T_in) - (mdot / (S * g.rho(T_in, p_B)))^2 / 2);
        else
            P = 0;
        end
    end

    function [F, out] = algebra(z, x, t)
        ht_s = z(1); T0n = z(2); T1n = z(3); v1 = z(4); pR1 = z(5); ht_r1 = z(6); T2n = z(7); T3n = z(8);
        m_v = z(9); ht_v = z(10); p4 = z(11); T4n = z(12); v2 = z(13); pR2 = z(14); ht_r2 = z(15);
        T8n = z(16); T6n = z(17); ht_m = z(18); T7n = z(19);
        p_ch = x(1); T_ch = x(2);
        p0n = p.p0;
        p1n = p0n + signal(1, t);
        V_flow = signal(2, t);
        rho_ch = g.rho(T_ch, p_ch);
        h_ch = g.h(T_ch);
        chamber_ht = @(mdot) h_ch + (mdot / (S * rho_ch))^2 / 2;
        % 고정 국부 조임 n1 → n2. 압력 원천의 유량은 조임 유량과 같다.
        [F_mom1, F_rec1, m_r] = restriction(g, p.S_in, S, Cd, B_lam, p1n, p_ch, v1, pR1, ht_r1);
        % 저장조 n0과 등엔트로피 압력 원천 n0 → n1.
        Phi_res = port_energy(g, S, p0n, T0n, -m_r, reservoir_ht(p.T0, p0n, -m_r));
        [P_s, Phi_sA, Phi_sB] = isentropic_source(m_r, ht_s, p0n, T0n, p1n, T1n);
        Phi_rA = port_energy(g, S, p1n, T1n, m_r, ht_r1);
        Phi_rB = port_energy(g, S, p_ch, T2n, -m_r, ht_r1);
        % 체적실 포트 A (n2), B (n3), C (n6).
        Phi_cA = port_energy(g, S, p_ch, T2n, m_r, chamber_ht(m_r));
        Phi_cB = port_energy(g, S, p_ch, T3n, -m_v, chamber_ht(-m_v));
        m_m = p.mdot_C;
        Phi_cC = port_energy(g, S, p_ch, T6n, -m_m, chamber_ht(-m_m));
        % 부피 유량 원천 n3 → n4 (실제 조건: V ≥ 0이면 B 쪽 나가는 온도의 밀도).
        [P_v, Phi_vA, Phi_vB] = isentropic_source(m_v, ht_v, p_ch, T3n, p4, T4n);
        T_outB = total_enthalpy_temperature(g, ht_v, m_v, S, p4);
        % 유량 센서 n4 → n5, 고정 국부 조임 n5 → n8, 대기 저장조 n8.
        [F_mom2, F_rec2, m_r2] = restriction(g, p.S_out, S, Cd, B_lam, p4, g.p_atm, v2, pR2, ht_r2);
        Phi_r2A = port_energy(g, S, p4, T4n, m_r2, ht_r2);
        Phi_r2B = port_energy(g, S, g.p_atm, T8n, -m_r2, ht_r2);
        Phi_atm8 = port_energy(g, S, g.p_atm, T8n, m_r2, reservoir_ht(T_res_default, g.p_atm, m_r2));
        % 일정 질량 유량 원천 (일률 없음) n6 → n7, 대기 저장조 n7.
        Phi_mA = port_energy(g, S, p_ch, T6n, m_m, ht_m);
        Phi_mB = port_energy(g, S, g.p_atm, T7n, -m_m, ht_m);
        Phi_atm7 = port_energy(g, S, g.p_atm, T7n, m_m, reservoir_ht(T_res_default, g.p_atm, m_m));
        F = [
            (Phi_sA + Phi_sB + P_s) / 1e2
            (Phi_res + Phi_sA) / 1e2
            (Phi_sB + Phi_rA) / 1e2
            F_mom1 / 1e5
            F_rec1 / 1e5
            (Phi_rA + Phi_rB) / 1e2
            (Phi_rB + Phi_cA) / 1e2
            (Phi_cB + Phi_vA) / 1e2
            (m_v - V_flow * g.rho(T_outB, p4)) / 1e-4
            (Phi_vA + Phi_vB + P_v) / 1e2
            (m_v - m_r2) / 1e-4
            (Phi_vB + Phi_r2A) / 1e2
            F_mom2 / 1e5
            F_rec2 / 1e5
            (Phi_r2A + Phi_r2B) / 1e2
            (Phi_r2B + Phi_atm8) / 1e2
            (Phi_cC + Phi_mA) / 1e2
            (Phi_mA + Phi_mB) / 1e2
            (Phi_mB + Phi_atm7) / 1e2
            ];
        out.mass_in = m_r - m_v - m_m;
        out.energy_in = Phi_cA + Phi_cB + Phi_cC;
        out.p1 = p1n;
        out.Phi_sensor = Phi_r2A;
    end

    function dx = rhs(t, x)
        persistent_z = newton(@(z) algebra(z, x, t), persistent_z, typical);
        [~, out] = algebra(persistent_z, x, t);
        Q = (x(3) - x(2)) / p.R_th;
        [dp_dt, dT_dt] = chamber_rates(g, p.V, x(1), x(2), out.mass_in, out.energy_in + Q);
        dTm = -Q / (p.m_th * p.c_th);
        dx = [dp_dt; dT_dt; dTm];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-11]);
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; p.Tm0], options);
y = zeros(numel(t), numel(spec.output_names));
for i = 1:numel(t)
    persistent_z = newton(@(z) algebra(z, X(i, :)', t(i)), persistent_z, typical);
    [~, out] = algebra(persistent_z, X(i, :)', t(i));
    z = persistent_z;
    m_v = z(9);
    p_ch = X(i, 1);
    y(i, :) = [m_v, m_v / rho_std, out.Phi_sensor, p_ch - out.p1, z(7) - z(3), p_ch, z(7)];
end
end
