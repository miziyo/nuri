function moist_air_basic_reference(output_folder, names, rel_tol)
% 작업 059e1: 습공기 기본 망 시험 모델의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: moist_air_basic_reference() -> benchmarks/data/reference_moist_air_basic_<이름>.csv
% 식은 Nuri 코드와 따로, Simscape 습공기 블록 설명의 꼴로 손으로 세웠다.
% - 물성: benchmarks/data/moist_air_tables.csv의 원자료에서 블록 식으로 파생 표를 만든다
%   (h는 0 °C 값을 뺌, c_p는 불균등 3점 차분, ln p_ws). 혼합 물성은 (1 − x̂) C_a + x̂ C_w, x̂ = clamp(x_w, 0, 1).
% - 포트 대류: Φ = (M_th + ṁ)/2 · ht_in − (M_th − ṁ)/2 · ht_I, ṁ_w = (M_w + ṁ)/2 · x_in − (M_w − ṁ)/2 · x_I.
% - 유동 저항은 Δp = f(ṁ)를 ṁ²의 2차식 근으로 푼 꼴, 국부 조임은 ṁ = blend(…) 꼴로 쓴다.
% - 체적실: 질량, 에너지, 수증기 식 (응결 blend 포함)을 상태 미분에 대해 푼다.
% - 대수 미지수는 매 상태 미분 계산에서 뉴턴으로 푼다. 야코비안 (유한 차분)은 수렴이 느려질 때만 다시 만든다.
% 표 절점과 blend 경계의 꺾임은 ode89의 걸음 조절이 처리한다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'MA1', 'MA2', 'MA3', 'MA4', 'MA5', 'MA6', 'MA7'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
for k = 1:numel(names)
    spec = moist_air_basic_models(names{k});
    switch names{k}
        case 'MA1'
            [t, y] = solve_ma1(spec, rel_tol);
        case 'MA2'
            [t, y] = solve_ma2(spec, rel_tol);
        case 'MA4'
            [t, y] = solve_ma4(spec, rel_tol);
        case 'MA5'
            [t, y] = solve_ma5(spec, rel_tol);
        case 'MA6'
            [t, y] = solve_ma6(spec, rel_tol);
        case 'MA7'
            [t, y] = solve_ma7(spec, rel_tol);
        case 'MA3'
            % 작업 059e2: MA2의 해와 체적실 출구 절점 n2의 상태에서 센서와 선택기 출력을 계산한다.
            [t, y, node] = solve_ma2(spec, rel_tol);
            y = [y, ma3_sensors(node, y(:, 2:10))];
    end
    file_id = fopen(fullfile(output_folder, ['reference_moist_air_basic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, expanded_names(spec)], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function names = expanded_names(spec)
names = {};
for k = 1:numel(spec.output_names)
    name = spec.output_names{k};
    if isfield(spec.output_widths, name)
        for j = 1:spec.output_widths.(name)
            names{end + 1} = sprintf('%s%d', name, j); %#ok<AGROW>
        end
    else
        names{end + 1} = name; %#ok<AGROW>
    end
end
end

%% 물성

function P = air_properties(overrides)
% 원자료 표와 스칼라에서 파생 표를 만든다 (Moist Air Properties (MA) 블록의 식).
raw = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'moist_air_tables.csv'));
P = struct('R_a', 287.047, 'R_w', 461.523, 'D_w', 25e-6, 'p_atm', 101325, 'T_atm', 293.15);
fields = fieldnames(overrides);
for k = 1:numel(fields)
    P.(fields{k}) = overrides.(fields{k});
end
P.T = raw(:, 1);
P.log_p_ws = log(raw(:, 2));
P.h_vap = raw(:, 3);
h_a_raw = raw(:, 4);
h_w_raw = raw(:, 5);
P.h_a = h_a_raw - lookup_linear(P.T, h_a_raw, 273.15);
P.h_w = h_w_raw - lookup_linear(P.T, h_w_raw, 273.15);
P.cp_a = slope_table(P.T, h_a_raw);
P.cp_w = slope_table(P.T, h_w_raw);
P.k_a = raw(:, 8);
% 작업 059f: 수송 물성 표 (μ, k, Pr = c_p μ/k)와 0 °C의 증발 엔탈피 h_w_vap_ref (관의 벽 응결).
P.mu_a = raw(:, 6);
P.mu_w = raw(:, 7);
P.k_w = raw(:, 9);
P.Pr_a = P.cp_a .* P.mu_a ./ P.k_a;
P.Pr_w = P.cp_w .* P.mu_w ./ P.k_w;
P.h_vap_ref = lookup_linear(P.T, P.h_vap, 273.15);
P.rho_a_atm = P.p_atm / (P.R_a * P.T_atm);
P.cp_a_atm = lookup_nearest(P.T, P.cp_a, P.T_atm);
P.k_a_atm = lookup_nearest(P.T, P.k_a, P.T_atm);
end

function slope = slope_table(T, h)
% 양 끝은 한쪽 차분, 안쪽은 불균등 3점 2차 다항식의 미분.
n = numel(T);
slope = zeros(n, 1);
slope(1) = (h(2) - h(1)) / (T(2) - T(1));
slope(n) = (h(n) - h(n - 1)) / (T(n) - T(n - 1));
for i = 2:n - 1
    a = T(i) - T(i - 1);
    b = T(i + 1) - T(i);
    % 2차 보간 다항식의 T(i)에서의 미분.
    slope(i) = (h(i + 1) - h(i)) / b * a / (a + b) + (h(i) - h(i - 1)) / a * b / (a + b);
end
end

function value = lookup_linear(grid, table, x)
% 선형 보간과 선형 외삽.
n = numel(grid);
i = find(grid <= x, 1, 'last');
if isempty(i)
    i = 1;
end
i = min(i, n - 1);
value = table(i) + (table(i + 1) - table(i)) * (x - grid(i)) / (grid(i + 1) - grid(i));
end

function value = lookup_nearest(grid, table, x)
% 선형 보간과 끝값 외삽.
value = lookup_linear(grid, table, min(max(x, grid(1)), grid(end)));
end

function f = fraction(x)
f = min(max(x, 0), 1);
end

function R = gas_constant(P, x)
R = (1 - fraction(x)) * P.R_a + fraction(x) * P.R_w;
end

function h = enthalpy(P, T, x)
h = (1 - fraction(x)) * lookup_linear(P.T, P.h_a, T) + fraction(x) * lookup_linear(P.T, P.h_w, T);
end

function cp = specific_heat(P, T, x)
cp = (1 - fraction(x)) * lookup_nearest(P.T, P.cp_a, T) + fraction(x) * lookup_nearest(P.T, P.cp_w, T);
end

function ratio = vapor_pressure_ratio(P, p, T)
% p/p_ws(T).
ratio = exp(log(p) - lookup_linear(P.T, P.log_p_ws, T));
end

function x = mole_to_mass(P, y)
% 수증기 몰분율 y_w → 비습도 x_w.
x = y / P.R_w / (y / P.R_w + (1 - y) / P.R_a);
end

function x = humidity_from_relative(P, p, T, RH)
% 상대 습도 지정 (RH_ws = 1): y_w = min(RH/(p/p_ws), 1/(p/p_ws)).
ratio = vapor_pressure_ratio(P, p, T);
y = min(max(RH / ratio, 0), min(1 / ratio, 1));
x = mole_to_mass(P, y);
end

function x = humidity_from_wet_bulb(P, p, T, Tw)
% 습구 온도 지정 (미량 기체 없음, RH_ws = 1). 습구 온도에서 포화된 공기와 엔탈피 균형.
y = min(1 / vapor_pressure_ratio(P, p, Tw), 1);
h_vap = lookup_linear(P.T, P.h_vap, Tw);
dh_a = lookup_linear(P.T, P.h_a, T) - lookup_linear(P.T, P.h_a, Tw);
dh_w = lookup_linear(P.T, P.h_w, T) - lookup_linear(P.T, P.h_w, Tw);
x = (y * P.R_a * h_vap - (1 - y) * P.R_w * dh_a) / ((P.R_w + y * (P.R_a - P.R_w)) * h_vap - (1 - y) * P.R_w * (dh_a - dh_w));
x = max(x, 0);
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

%% 부품 식

function ht = inner_total_enthalpy(P, p, T, x, mdot, S)
% h(T, x) + (R T/p)|R T/p| (ṁ/S)²/2.
v = gas_constant(P, x) * T / p;
ht = enthalpy(P, T, x) + v * abs(v) * (mdot / S)^2 / 2;
end

function F = convection(P, S, p, T, x, mdot, Phi, mdot_w, ht_I, x_I, L)
% 포트 대류 식 두 개 [에너지 W; 수증기 kg/s]. 절점 상태 (p, T, x), 포트로 들어가는 유량 (ṁ, Φ, ṁ_w).
% L: 길이 척도 (기본 √(4S/π), 관은 min(관 길이, 3√(4S/π))).
if nargin < 11
    L = sqrt(4 * S / pi);
end
G_th = P.k_a_atm / P.cp_a_atm * S / L;
G_w = P.D_w * P.rho_a_atm * S / L;
M_th = sqrt(mdot^2 + 4 * G_th^2);
M_w = sqrt(mdot^2 + 4 * G_w^2);
ht_in = inner_total_enthalpy(P, p, T, x, mdot, S);
F = [Phi - (M_th + mdot) / 2 * ht_in + (M_th - mdot) / 2 * ht_I
    mdot_w - (M_w + mdot) / 2 * x + (M_w - mdot) / 2 * x_I];
end

function F = reservoir(P, S, p, T, x, mdot, Phi, mdot_w, T_res, x_res)
% 저장조 (압력은 절점과 같음). 안쪽 전엔탈피는 저장조 상태와 포트 유량으로 계산한다.
ht_I = inner_total_enthalpy(P, p, T_res, x_res, mdot, S);
F = convection(P, S, p, T, x, mdot, Phi, mdot_w, ht_I, x_res);
end

function F = two_port_convection(P, S, pA, TA, xA, pB, TB, xB, mdot, Phi, mdot_w, ht_I, x_I)
% A로 (ṁ, Φ, ṁ_w), B로 (−ṁ, −Φ, −ṁ_w)가 들어간다. 두 포트가 ht_I, x_I를 함께 쓴다.
F = [convection(P, S, pA, TA, xA, mdot, Phi, mdot_w, ht_I, x_I)
    convection(P, S, pB, TB, xB, -mdot, -Phi, -mdot_w, ht_I, x_I)];
end

function F = resistance_quadratic(dp_nom, mdot_nom, pA, pB, mdot, lam)
% K₂ 꼴: p_A − p_B = K₂ ṁ √(ṁ² + ṁ_lam²). ṁ²에 대한 2차식의 근으로 ṁ을 구해 잔차 [kg/s]를 만든다
% (앞쪽 꼴은 ṁ = 0 근처에서 기울기가 작아 뉴턴이 크게 넘어간다). lam: 층류 비 (기본 1e-3).
if nargin < 6
    lam = 1e-3;
end
K = dp_nom / mdot_nom^2;
m_lam = lam * mdot_nom;
F = mdot - flow_from_drop(pA - pB, K, 1, m_lam^2);
end

function F = resistance_density(P, dp_nom, mdot_nom, rho_nom, pA, TA, xA, pB, TB, xB, mdot)
% K₁ 꼴: p_A − p_B = K₁ ṁ √((ṁ v_in)² + (ṁ_lam v̄)²), v = R T/p. 들어오는 쪽은 Δp의 부호로 고른다.
K = dp_nom * rho_nom / mdot_nom^2;
m_lam = 1e-3 * mdot_nom;
vA = gas_constant(P, xA) * TA / pA;
vB = gas_constant(P, xB) * TB / pB;
v_avg = (vA + vB) / 2;
if pA >= pB
    v_in = vA;
else
    v_in = vB;
end
F = mdot - flow_from_drop(pA - pB, K, v_in^2, (m_lam * v_avg)^2);
end

function mdot = flow_from_drop(dp, K, a, b)
% Δp = K ṁ √(a ṁ² + b)의 근: a ṁ⁴ + b ṁ² − (Δp/K)² = 0 → ṁ² = 2c/(b + √(b² + 4ac)), c = (Δp/K)².
c = (dp / K)^2;
m_squared = 2 * c / (b + sqrt(b^2 + 4 * a * c));
mdot = sign(dp) * sqrt(m_squared);
end

function F = restriction(P, S_R, S, pA, TnA, xnA, pB, TnB, xnB, mdot, Phi, mdot_w, ht_I, x_I, p_R, T_R, T_A, T_B)
% 국부 조임 (C_d 0.64, B_lam 0.999, choked_tol 0.05). 식 9개 [유량; 압력; 전엔탈피 3; 대류 4].
Cd = 0.64;
B_lam = 0.999;
R = gas_constant(P, x_I);
Dp_lam = (pA + pB) / 2 * (1 - B_lam);
rho_R = p_R / (R * T_R);
ratio_A = (p_R / pA) * (T_A / T_R);
ratio_B = (p_R / pB) * (T_B / T_R);
r = S_R / S;
K_AB = (1 + r) * (1 - ratio_A * r) - 2 * r * (1 - ratio_B * r);
K_BA = (1 + r) * (1 - ratio_B * r) - 2 * r * (1 - ratio_A * r);
K_lam = (1 - r)^2;
if pA > pB
    K_dp = blend(Dp_lam * K_lam, (pA - pB) * max(K_AB, K_lam), 0, Dp_lam, pA - pB);
elseif pA < pB
    K_dp = blend(Dp_lam * K_lam, (pB - pA) * max(K_BA, K_lam), 0, Dp_lam, pB - pA);
else
    K_dp = Dp_lam * K_lam;
end
m_unchoked = Cd * (pA - pB) * S_R * sqrt(abs(2 * rho_R / K_dp));
cp_R = specific_heat(P, T_R, x_I);
gamma = cp_R / (cp_R - R);
m_choked = Cd * S_R * sqrt(abs(p_R^2 * gamma / R / T_R));
if m_unchoked >= 0
    m_blend = blend(m_unchoked, m_choked, 0.95 * m_choked, m_choked, m_unchoked);
else
    m_blend = blend(m_unchoked, -m_choked, 0.95 * m_choked, m_choked, -m_unchoked);
end
if mdot > 0
    Dp_in_R = (mdot / Cd / S_R)^2 / 2 / rho_R * (1 + r) * (1 - ratio_A * r);
elseif mdot < 0
    Dp_in_R = (mdot / Cd / S_R)^2 / 2 / rho_R * (1 + r) * (1 - ratio_B * r);
else
    Dp_in_R = 0;
end
p_in = blend(pB, pA, -Dp_lam, Dp_lam, pA - pB);
F = [(mdot - m_blend) / 1e-4
    (p_R - (p_in - Dp_in_R)) / 1e4
    (ht_I - inner_total_enthalpy(P, pA, T_A, x_I, mdot, Cd * S)) / 1e3
    (ht_I - inner_total_enthalpy(P, pB, T_B, x_I, mdot, Cd * S)) / 1e3
    (ht_I - inner_total_enthalpy(P, p_R, T_R, x_I, mdot, Cd * S_R)) / 1e3
    scale_convection(two_port_convection(P, S, pA, TnA, xnA, pB, TnB, xnB, mdot, Phi, mdot_w, ht_I, x_I))];
end

function F = scale_convection(F)
% 대류 식 행 크기: 에너지 1e2 W, 수증기 1e-6 kg/s.
scales = repmat([1e2; 1e-6], numel(F) / 2, 1);
F = F ./ scales;
end

%% 체적실

function C = chamber(P, V, tau, p, T, x)
% 체적실 상태에서 계산하는 양: 밀도, 응결 유량, 내부 에너지, 출력 F.
R = gas_constant(P, x);
C.R = R;
C.rho = p / (R * T);
C.h = enthalpy(P, T, x);
C.cp = specific_heat(P, T, x);
C.x_I = fraction(x);
ratio = vapor_pressure_ratio(P, p, T);
if ratio >= 1
    x_ws = P.R_a / (P.R_a + P.R_w * (ratio - 1));
else
    x_ws = 1;
end
C.cond = blend(0, x - x_ws, 0, 0.01 * x_ws, x - x_ws) * C.rho * V / tau;
C.u_a = lookup_linear(P.T, P.h_a, T) - P.R_a * T;
C.u_w = lookup_linear(P.T, P.h_w, T) - P.R_w * T;
C.h_d = lookup_linear(P.T, P.h_w, T) - lookup_linear(P.T, P.h_vap, T);
y = x * P.R_w / R;
% 건공기 비율 (작은 값 보호, x_ag_min = 0.01).
x_ag = 1 - x;
if x_ag < 0.01
    x_ag = 0.01 * exp((x_ag - 0.01) / 0.01);
end
C.F = [p, T, y * ratio, x, y, (1 - x_ag) / x_ag, 0, 0, 0];
end

function F = chamber_port(P, C, S, p, T_node, x_node, T, mdot, Phi, mdot_w)
% 체적실 포트 (절점 압력 = 체적실 압력).
ht_I = C.h + (C.R * T / p) * abs(C.R * T / p) * (mdot / S)^2 / 2;
F = scale_convection(convection(P, S, p, T_node, x_node, mdot, Phi, mdot_w, ht_I, C.x_I));
end

function dx = chamber_rates(P, V, C, p, T, x, mdot, Phi, mdot_w)
% 질량, 에너지, 수증기 식을 (ṗ, Ṫ, ẋ_w)에 대해 푼다. 유량은 응결 전의 합이다.
m_tot = mdot - C.cond;
w_tot = mdot_w - C.cond;
E_tot = Phi - C.cond * C.h_d;
dT = (E_tot - C.u_a * m_tot - (C.u_w - C.u_a) * w_tot) / ((C.cp / C.R - 1) * p / T * V);
dp = (P.R_a / C.R * m_tot - (P.R_a - P.R_w) / C.R * w_tot) * C.R * T / V + dT * p / T;
dxw = (w_tot - x * m_tot) / (C.rho * V);
dx = [dp; dT; dxw];
end

%% 뉴턴

function [z, J] = newton(residual, z, typical, J)
% 뉴턴 반복. 야코비안 J (유한 차분)는 처음과 수렴이 느릴 때만 다시 만든다.
% 멈춤: 걸음이 상대 1e-13보다 작다. 잔차가 반올림 수준에서 더 줄지 않을 때도 그 걸음이 작으면 멈춘다.
F = residual(z);
if isempty(J)
    J = jacobian(residual, z, typical);
end
fresh = false;
for iteration = 1:100
    step = scaled_solve(J, F, max(typical, abs(z)));
    size_ratio = max(abs(step) ./ max(typical, abs(z)));
    candidate = z - step;
    F_candidate = residual(candidate);
    if all(isfinite(F_candidate)) && norm(F_candidate) <= 0.5 * norm(F)
        z = candidate;
        F = F_candidate;
        fresh = false;
        if size_ratio < 1e-13
            return
        end
        continue
    end
    if size_ratio < 1e-11
        % 반올림 수준: 남은 걸음이 작다.
        if all(isfinite(F_candidate)) && norm(F_candidate) <= norm(F)
            z = candidate;
        end
        return
    end
    if ~fresh
        J = jacobian(residual, z, typical);
        fresh = true;
        continue
    end
    % 새 야코비안에서도 반 넘게 줄지 않으면 걸음을 줄여 잔차가 주는 점을 찾는다.
    scale = 1;
    for halving = 1:40
        candidate = z - scale * step;
        F_candidate = residual(candidate);
        if all(isfinite(F_candidate)) && norm(F_candidate) < norm(F)
            break
        end
        scale = scale / 2;
    end
    z = candidate;
    F = F_candidate;
    J = jacobian(residual, z, typical);
end
% 반올림 수준의 잔차에서 걸음 크기 조건만 못 맞춘 경우 (0에 가까운 미지수의 상대 걸음)는 수렴으로 본다.
if norm(F) < 1e-9
    return
end
% 유량 부호가 바뀌는 해 근처에서는 위쪽 상태가 바뀌어 잔차 노름이 꺾인다. 노름이 줄 때만 받는 걸음은 그 꺾임에서
% 멈춘다. 매번 새 야코비안으로 감쇠 없는 뉴턴을 몇 번 더 한다 (잔차가 잠시 커져도 받는다).
for iteration = 1:30
    J = jacobian(residual, z, typical);
    step = scaled_solve(J, F, max(typical, abs(z)));
    z = z - step;
    F = residual(z);
    if all(isfinite(F)) && max(abs(step) ./ max(typical, abs(z))) < 1e-11 && norm(F) < 1e-9
        return
    end
end
error('moist_air_basic_reference:newton', 'Newton did not converge (|F| = %g)', norm(F));
end

function [z, J] = continued_newton(algebra, z, typical, J, t, X, i)
% 출력 시각 i의 대수 해. 바로 풀리지 않으면 앞 출력 시각에서 시각과 상태를 선형으로 이어 작은 걸음으로 푼다.
try
    [z, J] = newton(@(zz) algebra(zz, X(i, :)', t(i)), z, typical, J);
    return
catch
end
if i == 1
    error('moist_air_basic_reference:start', 'no algebraic solution at the start');
end
steps = 64;
for k = 1:steps
    w = k / steps;
    time = (1 - w) * t(i - 1) + w * t(i);
    state = ((1 - w) * X(i - 1, :) + w * X(i, :))';
    J = [];
    [z, J] = newton(@(zz) algebra(zz, state, time), z, typical, J);
end
end

function step = scaled_solve(J, F, column_scale)
% J step = F를 행과 열 크기를 맞춘 뒤 푼다. 흐름이 0에 가까우면 ht_I 열이 매우 작아 크기 맞춤이 필요하다.
scaled = J .* column_scale(:)';
row_scale = 1 ./ max(abs(scaled), [], 2);
row_scale(~isfinite(row_scale)) = 1;
step = column_scale(:) .* ((scaled .* row_scale) \ (F .* row_scale));
end

function J = jacobian(residual, z, typical)
n = numel(z);
J = zeros(n);
for k = 1:n
    h = 1e-7 * max(typical(k), abs(z(k)));
    zp = z;
    zp(k) = zp(k) + h;
    zm = z;
    zm(k) = zm(k) - h;
    J(:, k) = (residual(zp) - residual(zm)) / (2 * h);
end
end

%% MA1

function [t, y] = solve_ma1(spec, rel_tol)
P = air_properties(struct());
p = spec.p;
S = p.area_port;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
x_out = p.x_w_out;
x_side = p.HR_C / (1 + p.HR_C);
p_atm = P.p_atm;
T_out = P.T_atm;
% z = [T0 x0 T2 x2 T3 x3 T4 x4 T6 x6 T7 x7 | ṁ_r Φ_r ṁw_r ht_r xI_r p_R T_R T_A T_B | ṁ_b Φ_b ṁw_b ht_b xI_b | ṁ_c Φ_c ṁw_c ht_c xI_c].
h0 = enthalpy(P, 315, 0.01);
% 시작 추정: t = 0에서 조임으로 약 1.5e-3 kg/s가 들어오고 C 가지로 약 3e-3 kg/s가 들어온다.
h_c = enthalpy(P, 310, 0.004);
z = [320; 0.0104; 318; 0.0104; 315; 0.007; 293.15; 0.005; 312; 0.0045; 310; 0.004; ...
    1.5e-3; 1.5e-3 * h0; 1.5e-5; h0; 0.0104; 1.05e5; 318; 320; 318; ...
    -1e-4; -1e-4 * h0; -7e-7; h0; 0.007; -3e-3; -3e-3 * h_c; -1.2e-5; h_c; 0.004];
typical = [1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; ...
    1e-4; 1; 1e-6; 1e4; 1e-3; 1e4; 1; 1; 1; 1e-4; 1; 1e-6; 1e4; 1e-3; 1e-4; 1; 1e-6; 1e4; 1e-3];
J = [];
x_init = humidity_from_relative(P, p.pc0, p.Tc0, p.RHc0);

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); T2 = z(3); x2 = z(4); T3 = z(5); x3 = z(6); T4 = z(7); x4 = z(8);
        T6 = z(9); x6 = z(10); T7 = z(11); x7 = z(12);
        m_r = z(13); Phi_r = z(14); w_r = z(15); ht_r = z(16); xI_r = z(17); p_R = z(18); T_R = z(19);
        T_A = z(20); T_B = z(21);
        m_b = z(22); Phi_b = z(23); w_b = z(24); ht_b = z(25); xI_b = z(26);
        m_c = z(27); Phi_c = z(28); w_c = z(29); ht_c = z(30); xI_c = z(31);
        p_c = s(1); T_c = s(2); x_c = s(3);
        C = chamber(P, p.V, 1e-3, p_c, T_c, x_c);
        p0 = signal(1, t);
        T_in = signal(2, t);
        x_in = humidity_from_relative(P, p0, T_in, signal(3, t));
        S_R = min(max(signal(4, t), 1e-10), p.S_max);
        % 입력 저장조 n0 (유량 −ṁ_r). 유량 센서가 n0과 n1을 같은 상태로 잇는다.
        F_in = scale_convection(reservoir(P, S, p0, T0, x0, -m_r, -Phi_r, -w_r, T_in, x_in));
        F_r = restriction(P, S_R, S, p0, T0, x0, p_c, T2, x2, m_r, Phi_r, w_r, ht_r, xI_r, p_R, T_R, T_A, T_B);
        % 체적실 포트 A (n2), B (n3), C (n6).
        F_cA = chamber_port(P, C, S, p_c, T2, x2, T_c, m_r, Phi_r, w_r);
        F_cB = chamber_port(P, C, S, p_c, T3, x3, T_c, -m_b, -Phi_b, -w_b);
        F_cC = chamber_port(P, C, S, p_c, T6, x6, T_c, -m_c, -Phi_c, -w_c);
        % 유동 저항 n3 → n4 (K₂)와 대기 저장조 n4.
        F_b = [resistance_quadratic(p.dp_B, p.mdot_B, p_c, p_atm, m_b) / 1e-4
            scale_convection(two_port_convection(P, S, p_c, T3, x3, p_atm, T4, x4, m_b, Phi_b, w_b, ht_b, xI_b))];
        F_out = scale_convection(reservoir(P, S, p_atm, T4, x4, m_b, Phi_b, w_b, T_out, x_out));
        % 유동 저항 n6 → n7 (K₁)와 지정 저장조 n7.
        F_c = [resistance_density(P, p.dp_C, p.mdot_C, p.rho_C, p_c, T6, x6, p.p_C, T7, x7, m_c) / 1e-4
            scale_convection(two_port_convection(P, S, p_c, T6, x6, p.p_C, T7, x7, m_c, Phi_c, w_c, ht_c, xI_c))];
        F_side = scale_convection(reservoir(P, S, p.p_C, T7, x7, m_c, Phi_c, w_c, p.T_C, x_side));
        F = [F_in; F_r; F_cA; F_cB; F_cC; F_b; F_out; F_c; F_side];
        out.C = C;
        out.p0 = p0;
        out.mdot = m_r - m_b - m_c;
        out.Phi = Phi_r - Phi_b - Phi_c;
        out.mdot_w = w_r - w_b - w_c;
    end

    function ds = rhs(t, s)
        [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        [~, out] = algebra(z, s, t);
        Q = (s(4) - s(2)) / p.R_th;
        dc = chamber_rates(P, p.V, out.C, s(1), s(2), s(3), out.mdot, out.Phi + Q, out.mdot_w);
        ds = [dc; -Q / (p.m_th * p.c_th)];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16; 1e-11]);
z_start = z;
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; x_init; p.Tm0], options);
% 출력 계산은 시작 추정에서 다시 시작해 출력 시각 순서로 이어 푼다.
z = z_start;
J = [];
y = zeros(numel(t), 19);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, out] = algebra(z, X(i, :)', t(i));
    p_c = X(i, 1);
    m_r = z(13);
    v0 = gas_constant(P, z(2)) * z(1) / out.p0;
    y(i, :) = [m_r, m_r * v0, z(14), z(15), out.C.cond, out.C.F, p_c, z(3), p_c - out.p0, z(3) - z(1), p_c - p_atm];
end
end

%% MA2

function [t, y, node] = solve_ma2(spec, rel_tol)
P = air_properties(struct('p_atm', 0.95e5, 'D_w', 30e-6));
p = spec.p;
S = p.area_port;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
p_atm = P.p_atm;
x_in = humidity_from_wet_bulb(P, p.p0, p.T0, p.Tw0);
x_out = mole_to_mass(P, p.y_out);
% 표준 조건 밀도 (101325 Pa, 293.15 K, RH 0.65).
y_std = 0.65 / vapor_pressure_ratio(P, 101325, 293.15);
rho_std = 101325 / (P.R_a / (1 - (1 - P.R_a / P.R_w) * y_std) * 293.15);
% z = [T0 x0 T1 x1 T2 x2 T4 x4 | ṁ_r Φ_r ṁw_r ht_r xI_r p_R T_R T_A T_B | ṁ_b Φ_b ṁw_b ht_b xI_b].
h0 = enthalpy(P, 298, 0.015);
z = [300; 0.015; 298; 0.015; 298; 0.015; 295; 0.01; 5e-3; 500; 7e-5; h0; 0.015; 1.1e5; 298; 300; 298; ...
    5e-3; 500; 7e-5; h0; 0.015];
typical = [1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1e-4; 1; 1e-6; 1e4; 1e-3; 1e4; 1; 1; 1; 1e-4; 1; 1e-6; 1e4; 1e-3];
J = [];
x_init = humidity_from_relative(P, p.pc0, p.Tc0, p.RHc0);

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); T1 = z(3); x1 = z(4); T2 = z(5); x2 = z(6); T4 = z(7); x4 = z(8);
        m_r = z(9); Phi_r = z(10); w_r = z(11); ht_r = z(12); xI_r = z(13); p_R = z(14); T_R = z(15);
        T_A = z(16); T_B = z(17);
        m_b = z(18); Phi_b = z(19); w_b = z(20); ht_b = z(21); xI_b = z(22);
        p_c = s(1); T_c = s(2); x_c = s(3);
        C = chamber(P, p.V, p.tau_cond, p_c, T_c, x_c);
        F_in = scale_convection(reservoir(P, S, p.p0, T0, x0, -m_r, -Phi_r, -w_r, p.T0, x_in));
        F_r = restriction(P, p.S_R, S, p.p0, T0, x0, p_c, T1, x1, m_r, Phi_r, w_r, ht_r, xI_r, p_R, T_R, T_A, T_B);
        F_cA = chamber_port(P, C, S, p_c, T1, x1, T_c, m_r, Phi_r, w_r);
        % 체적실 B (n2). 유량 센서가 n2와 n3을 같은 상태로 잇는다.
        F_cB = chamber_port(P, C, S, p_c, T2, x2, T_c, -m_b, -Phi_b, -w_b);
        F_b = [resistance_quadratic(p.dp, p.mdot, p_c, p_atm, m_b) / 1e-4
            scale_convection(two_port_convection(P, S, p_c, T2, x2, p_atm, T4, x4, m_b, Phi_b, w_b, ht_b, xI_b))];
        F_out = scale_convection(reservoir(P, S, p_atm, T4, x4, m_b, Phi_b, w_b, p.T_out, x_out));
        F = [F_in; F_r; F_cA; F_cB; F_b; F_out];
        out.C = C;
        out.mdot = m_r - m_b;
        out.Phi = Phi_r - Phi_b;
        out.mdot_w = w_r - w_b;
    end

    function ds = rhs(t, s)
        [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        [~, out] = algebra(z, s, t);
        Q = (signal(1, t) - s(2)) / p.R_th;
        ds = chamber_rates(P, p.V, out.C, s(1), s(2), s(3), out.mdot, out.Phi + Q, out.mdot_w);
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16]);
z_start = z;
[t, X] = ode89(@rhs, times, [p.pc0; p.Tc0; x_init], options);
% 출력 계산은 시작 추정에서 다시 시작해 출력 시각 순서로 이어 푼다.
z = z_start;
J = [];
y = zeros(numel(t), 13);
% node: 체적실 출구 절점 n2의 [p, T, x_w] (센서 출력용).
node = zeros(numel(t), 3);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, out] = algebra(z, X(i, :)', t(i));
    m_b = z(18);
    y(i, :) = [out.C.cond, out.C.F, m_b, m_b / rho_std, z(20)];
    node(i, :) = [X(i, 1), z(5), z(6)];
end
end

%% 작업 059e2: 센서와 선택기

function y = ma3_sensors(node, F)
% MA3 출력 6~25: 습구 온도, 상대 습도, h·ρ·c_p·s (기준 온도 액체, 혼합), μ·ν·k·Pr, 선택기 둘.
% 식은 Simscape 습공기 센서 블록 설명의 꼴로 손으로 세웠다. 물성은 MA2와 같다 (p_atm 0.95e5 Pa).
P = air_properties(struct('p_atm', 0.95e5, 'D_w', 30e-6));
raw = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'moist_air_tables.csv'));
h_a_raw = raw(:, 4);
h_w_raw = raw(:, 5);
% ∫dh/T 표: 칸마다 Δh ln(T₂/T₁)/(T₂ − T₁)의 누적.
weights = log(P.T(2:end) ./ P.T(1:end - 1)) ./ diff(P.T);
int_a = [0; cumsum(diff(h_a_raw) .* weights)];
int_w = [0; cumsum(diff(h_w_raw) .* weights)];
mu_a = raw(:, 6);
mu_w = raw(:, 7);
k_a = raw(:, 8);
k_w = raw(:, 9);
Pr_a = P.cp_a .* mu_a ./ k_a;
Pr_w = P.cp_w .* mu_w ./ k_w;
h_vap_ref = lookup_linear(P.T, P.h_vap, 273.15);
y = zeros(size(node, 1), 20);
for i = 1:size(node, 1)
    p = node(i, 1);
    T = node(i, 2);
    x = node(i, 3);
    xf = fraction(x);
    R = gas_constant(P, x);
    y_w = x * P.R_w / R;
    % 습구 온도: x = f(T_w)를 fzero로 푼다.
    Tw = fzero(@(Tw) wet_bulb_humidity(P, p, T, Tw) - x, T, optimset('TolX', 1e-14));
    RH = vapor_pressure_ratio(P, p, T) * y_w;
    h = (1 - xf) * lookup_linear(P.T, P.h_a, T) + xf * (lookup_linear(P.T, P.h_w, T) + h_vap_ref);
    rho = p / (R * T);
    cp = specific_heat(P, T, x);
    integral = (1 - xf) * lookup_linear(P.T, int_a, T) + xf * lookup_linear(P.T, int_w, T);
    integral_atm = (1 - xf) * lookup_linear(P.T, int_a, P.T_atm) + xf * lookup_linear(P.T, int_w, P.T_atm);
    y_a = 1 - y_w;
    s_mix = -((1 - x) * P.R_a * safe_log(y_a) + x * P.R_w * safe_log(y_w));
    s = integral - integral_atm - R * log(p / P.p_atm) + s_mix;
    mix = @(ta, tw) (1 - y_w) * lookup_nearest(P.T, ta, T) + y_w * lookup_nearest(P.T, tw, T);
    mu = mix(mu_a, mu_w);
    y(i, :) = [Tw, RH, h, rho, cp, s, mu, mu / rho, mix(k_a, k_w), mix(Pr_a, Pr_w), ...
        F(i, 1), F(i, 2), F(i, 3), F(i, 7), F(i, 9), F(i, 1), F(i, 2), F(i, 6), F(i, 8), F(i, 9)];
end
end

function value = safe_log(y)
% 몰분율이 0 이하이면 로그 항은 0이다.
if y > 0
    value = log(y);
else
    value = 0;
end
end

function x = wet_bulb_humidity(P, p, T, Tw)
% 단열 포화 식 (미량 기체 없음, RH_ws = 1). p_ws만 T_min..T_max로 자른 T_w로 조회한다.
Tw_lim = min(max(Tw, 216.6), 623.15);
y_ws = 1 / vapor_pressure_ratio(P, p, Tw_lim);
h_vap = lookup_linear(P.T, P.h_vap, Tw);
dh_a = lookup_linear(P.T, P.h_a, T) - lookup_linear(P.T, P.h_a, Tw);
dh_w = lookup_linear(P.T, P.h_w, T) - lookup_linear(P.T, P.h_w, Tw);
x = (y_ws * P.R_a * h_vap - (1 - y_ws) * P.R_w * dh_a) / ...
    ((P.R_w + y_ws * (P.R_a - P.R_w)) * h_vap - (1 - y_ws) * P.R_w * (dh_a - dh_w));
end

%% 작업 059e3a: 압력·유량 원천과 수분 분리기

function [int_a, int_w] = entropy_integral_tables(P)
% ∫dh/T 표: 칸마다 Δh ln(T₂/T₁)/(T₂ − T₁)의 누적 (시작값 0. 차이만 쓴다).
raw = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'moist_air_tables.csv'));
weights = log(P.T(2:end) ./ P.T(1:end - 1)) ./ diff(P.T);
int_a = [0; cumsum(diff(raw(:, 4)) .* weights)];
int_w = [0; cumsum(diff(raw(:, 5)) .* weights)];
end

function F = source_equations(P, SA, SB, pA, TA, xA, pB, TB, xB, mdot, PhiA, PhiB, mdot_w, ht_I, x_I, T_out, T_in)
% 원천의 공통 식 (원천 식 하나 제외): [균형; A 대류 2; B 대류 2; 나가는 온도 2; 등엔트로피 2].
% T_out = [T_out,A; T_out,B], T_in = [T_in,A; T_in,B] (빈 배열이면 그 식이 없다).
% 일률: ṁ ≥ 0이면 ṁ (ht_I − ht_in,A), 아니면 −ṁ (ht_I − ht_in,B). ht_in,A = h(T_in,A) + (R T_in,A/p_A)|·|(ṁ/S_A)²/2.
% 등엔트로피: ∫dh/T(T_out,B) − R ln p_B = ∫dh/T(T_in,A) − R ln p_A, B→A도 같은 꼴. 모두 x_I로 섞는다.
F_conv = [convection(P, SA, pA, TA, xA, mdot, PhiA, mdot_w, ht_I, x_I)
    convection(P, SB, pB, TB, xB, -mdot, PhiB, -mdot_w, ht_I, x_I)];
F_out = [];
if ~isempty(T_out)
    F_out = [inner_total_enthalpy(P, pA, T_out(1), x_I, mdot, SA) - ht_I
        inner_total_enthalpy(P, pB, T_out(2), x_I, mdot, SB) - ht_I] / 1e3;
end
power = 0;
F_isen = [];
if ~isempty(T_in)
    int_a = P.int_a;
    int_w = P.int_w;
    xf = fraction(x_I);
    I = @(T) (1 - xf) * lookup_linear(P.T, int_a, T) + xf * lookup_linear(P.T, int_w, T);
    R = gas_constant(P, x_I);
    F_isen = [I(T_out(2)) - R * log(pB) - I(T_in(1)) + R * log(pA)
        I(T_out(1)) - R * log(pA) - I(T_in(2)) + R * log(pB)];
    if mdot >= 0
        power = mdot * (ht_I - inner_total_enthalpy(P, pA, T_in(1), x_I, mdot, SA));
    else
        power = -mdot * (ht_I - inner_total_enthalpy(P, pB, T_in(2), x_I, mdot, SB));
    end
end
F = [(PhiA + PhiB + power) / 1e2; scale_convection(F_conv); F_out; F_isen];
end

function [W, Phi_W] = separator_removal(P, f, condensed, m_lam, TA, xA, TB, xB, mA, mB)
% 분리기의 제거 유량: ṁ_avg = (ṁ_A − ṁ_B)/2, 전환 tanh(3 ṁ_avg/ṁ_lam). 들어오는 쪽 절점의 x와 T를 쓴다.
m_avg = (mA - mB) / 2;
transition = tanh(3 * m_avg / m_lam);
if m_avg > 0
    W = f * mA * transition * xA;
    T = TA;
elseif m_avg < 0
    W = -f * mB * transition * xB;
    T = TB;
else
    W = 0;
    Phi_W = 0;
    return
end
h_w = lookup_linear(P.T, P.h_w, T);
if condensed
    h_w = h_w - lookup_linear(P.T, P.h_vap, T);
end
Phi_W = W * h_w;
end

function [t, y] = solve_ma4(spec, rel_tol)
P = air_properties(struct());
% ∫dh/T 표는 한 번만 만든다 (원천의 등엔트로피 식).
[P.int_a, P.int_w] = entropy_integral_tables(P);
p = spec.p;
S = p.area_port;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
x_R1 = humidity_from_relative(P, p.p0, p.T0, p.RH0);
x_R2 = humidity_from_relative(P, p.p_out, p.T_out, p.RH_out);
m_lam_s = p.lam * p.mdot_s;
h0 = enthalpy(P, 300, 0.01);
% z = [T0 x0 p1 T1 x1 T2 x2 T3 x3 T4 x4 T5 x5 T6 x6 (15)
%      | 압력 원천: ṁ Φ_A Φ_B ṁ_w ht x_I T_oA T_oB T_iA T_iB (16~25)
%      | 저항: ṁ Φ ṁ_w ht x_I (26~30)
%      | 분리기: ṁ_A ṁ_B Φ_A Φ_B ṁ_wA ṁ_wB ht x_I (31~38)
%      | 유량 원천: ṁ Φ_A Φ_B ṁ_w ht x_I T_oA T_oB T_iA T_iB (39~48)].
z = [300; 0.013; 1.05e5; 300; 0.013; 300; 0.013; 300; 0.011; 305; 0.011; 305; 0.011; 310; 0.008; ...
    1e-3; 30; -30; 1e-5; h0; 0.013; 300; 300; 300; 300; ...
    1e-3; 30; 1e-5; h0; 0.013; ...
    1e-3; -1e-3; 30; -30; 1e-5; -1e-5; h0; 0.012; ...
    1e-3; 30; -30; 1e-5; h0; 0.011; 305; 305; 305; 305];
typical = [1; 1e-3; 1e4; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; 1; 1e-3; ...
    1e-4; 1; 1; 1e-6; 1e4; 1e-3; 1; 1; 1; 1; ...
    1e-4; 1; 1e-6; 1e4; 1e-3; ...
    1e-4; 1e-4; 1; 1; 1e-6; 1e-6; 1e4; 1e-3; ...
    1e-4; 1; 1; 1e-6; 1e4; 1e-3; 1; 1; 1; 1];
J = [];

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); p1 = z(3); T1 = z(4); x1 = z(5); T2 = z(6); x2 = z(7); T3 = z(8); x3 = z(9);
        T4 = z(10); x4 = z(11); T5 = z(12); x5 = z(13); T6 = z(14); x6 = z(15);
        ps = z(16:25); r = z(26:30); sp = z(31:38); fs = z(39:48);
        C1 = chamber(P, p.V, 1e-3, s(1), s(2), s(3));
        C2 = chamber(P, p.V, 1e-3, s(4), s(5), s(6));
        pC1 = s(1); pC2 = s(4);
        % 저장조 1 (n0): 압력 원천 A가 가져가는 유량의 반대.
        F_R1 = scale_convection(reservoir(P, S, p.p0, T0, x0, -ps(1), -ps(2), -ps(4), p.T0, x_R1));
        % 압력 원천: p1 − p0 = u1.
        F_ps = [(p1 - p.p0 - signal(1, t)) / 1e3
            source_equations(P, S, S, p.p0, T0, x0, p1, T1, x1, ps(1), ps(2), ps(3), ps(4), ps(5), ps(6), ps(7:8), ps(9:10))];
        % n1의 보존: 원천 B로 (−ṁ, Φ_B, −ṁ_w), 저항 A로 (ṁ_r, Φ_r, ṁ_w,r).
        F_n1 = [(r(1) - ps(1)) / 1e-4; (ps(3) + r(2)) / 1e2; (r(3) - ps(4)) / 1e-6];
        F_r = [resistance_quadratic(p.dp_r, p.mdot_r, p1, pC1, r(1), p.lam) / 1e-4
            scale_convection(two_port_convection(P, S, p1, T1, x1, pC1, T2, x2, r(1), r(2), r(3), r(4), r(5)))];
        F_c1 = [chamber_port(P, C1, S, pC1, T2, x2, s(2), r(1), r(2), r(3))
            chamber_port(P, C1, S, pC1, T3, x3, s(2), -sp(1), -sp(3), -sp(5))];
        % 분리기: 질량이 보존되지 않는다.
        [W, Phi_W] = separator_removal(P, p.f_w, true, m_lam_s, T3, x3, T4, x4, sp(1), sp(2));
        F_s = [resistance_quadratic(p.dp_s, p.mdot_s, pC1, pC2, sp(1), p.lam) / 1e-4
            (sp(1) + sp(2) - W) / 1e-4
            (sp(5) + sp(6) - W) / 1e-6
            (sp(3) + sp(4) - Phi_W) / 1e2
            scale_convection(convection(P, S, pC1, T3, x3, sp(1), sp(3), sp(5), sp(7), sp(8)))
            scale_convection(convection(P, S, pC2, T4, x4, sp(2), sp(4), sp(6), sp(7), sp(8)))];
        F_c2 = [chamber_port(P, C2, S, pC2, T4, x4, s(5), -sp(2), -sp(4), -sp(6))
            chamber_port(P, C2, S, pC2, T5, x5, s(5), -fs(1), -fs(2), -fs(4))];
        % 유량 원천: 실제 조건 부피 유량 V. 밀도는 나가는 쪽 (V ≥ 0이면 B)의 p/(R(x_I) T_out).
        V = signal(2, t);
        R_I = gas_constant(P, fs(6));
        if V >= 0
            rho_out = p.p_out / (R_I * fs(8));
        else
            rho_out = pC2 / (R_I * fs(7));
        end
        F_fs = [(fs(1) - V * rho_out) / 1e-4
            source_equations(P, S, S, pC2, T5, x5, p.p_out, T6, x6, fs(1), fs(2), fs(3), fs(4), fs(5), fs(6), fs(7:8), fs(9:10))];
        % 저장조 2 (n6 = n7, 유량 센서가 같은 상태로 잇는다): 원천 B가 내보내는 유량.
        F_R2 = scale_convection(reservoir(P, S, p.p_out, T6, x6, fs(1), -fs(3), fs(4), p.T_out, x_R2));
        F = [F_R1; F_ps; F_n1; F_r; F_c1; F_s; F_c2; F_fs; F_R2];
        out.C1 = C1;
        out.C2 = C2;
        out.W = W;
        out.in1 = [r(1) - sp(1); r(2) - sp(3); r(3) - sp(5)];
        out.in2 = [-sp(2) - fs(1); -sp(4) - fs(2); -sp(6) - fs(4)];
    end

    function ds = rhs(t, s)
        % 뉴턴이 실패하면 새 야코비안으로 다시 풀고, 그래도 안 되면 마지막으로 푼 시각과 상태에서 선형으로 이어 푼다.
        try
            [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        catch
            try
                [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, []);
            catch
                for k = 1:32
                    w = k / 32;
                    [z, J] = newton(@(zz) algebra(zz, (1 - w) * s_solved + w * s, (1 - w) * t_solved + w * t), ...
                        z, typical, []);
                end
            end
        end
        t_solved = t;
        s_solved = s;
        [~, out] = algebra(z, s, t);
        d1 = chamber_rates(P, p.V, out.C1, s(1), s(2), s(3), out.in1(1), out.in1(2), out.in1(3));
        d2 = chamber_rates(P, p.V, out.C2, s(4), s(5), s(6), out.in2(1), out.in2(2), out.in2(3));
        ds = [d1; d2];
    end

x1_0 = humidity_from_relative(P, p.p1_0, p.T1_0, p.RH1_0);
x2_0 = humidity_from_relative(P, p.p2_0, p.T2_0, p.RH2_0);
t_solved = 0;
s_solved = [p.p1_0; p.T1_0; x1_0; p.p2_0; p.T2_0; x2_0];
times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16; 1e-6; 1e-11; 1e-16]);
z_start = z;
[t, X] = ode89(@rhs, times, [p.p1_0; p.T1_0; x1_0; p.p2_0; p.T2_0; x2_0], options);
z = z_start;
J = [];
y = zeros(numel(t), 28);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, out] = algebra(z, X(i, :)', t(i));
    m_f = z(39);
    rho6 = p.p_out / (gas_constant(P, z(15)) * z(14));
    y(i, :) = [out.C1.cond, out.C1.F, out.W, 0, out.C2.cond, out.C2.F, m_f, m_f / rho6, -z(41), z(42), p.p_out, z(14)];
end
end

%% 059e3b 습기 원천

function [vapor, energy] = moisture_inflow(P, M, T_moisture, T_chamber, from_liquid)
% 습기 원천이 체적실에 주는 (ṁ_w, Φ). M > 0이면 더함 (습기 온도), 아니면 뺌 (체적실 온도).
% 엔탈피는 수증기 h_w(T_S), 액체에서 증발이면 h_w(T_S) − h_vap(T_S)다.
if M >= 0
    T_S = T_moisture;
else
    T_S = T_chamber;
end
h = lookup_linear(P.T, P.h_w, T_S);
if from_liquid
    h = h - lookup_linear(P.T, P.h_vap, T_S);
end
vapor = M;
energy = M * h;
end

function [t, y] = solve_ma5(spec, rel_tol)
% 체적실 1 (상수 습기 원천, 대기 온도 T_atm = 305 K)과 체적실 2 (S 포트의 입력 습기 원천, 액체에서 증발).
% 미량 기체 원천은 미량 기체 모델이 없으므로 식에 없다.
p = spec.p;
P = air_properties(struct('T_atm', p.T_atm));
S = p.area_port;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
x_R = humidity_from_relative(P, p.p0, p.T0, p.RH0);
x_init = humidity_from_relative(P, p.p_init, p.T_init, p.RH_init);
T_min = 216.6;
T_max = 623.15;
h0 = enthalpy(P, 300, 0.01);
% z = [T0 x0 | 저항 1: ṁ Φ ṁ_w ht x_I | T1 x1 | T2 x2 | 저항 2: ṁ Φ ṁ_w ht x_I | T3 x3] (18).
z = [300; 0.009; 1e-3; 30; 1e-5; h0; 0.009; 300; 0.011; 300; 0.011; 1e-4; 3; 1e-6; h0; 0.011; 300; 0.011];
typical = [1; 1e-3; 1e-4; 1; 1e-6; 1e4; 1e-3; 1; 1e-3; 1; 1e-3; 1e-4; 1; 1e-6; 1e4; 1e-3; 1; 1e-3];
J = [];

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); r1 = z(3:7); T1 = z(8); x1 = z(9); T2 = z(10); x2 = z(11); r2 = z(12:16);
        T3 = z(17); x3 = z(18);
        pC1 = s(1); pC2 = s(4);
        C1 = chamber(P, p.V, 1e-3, s(1), s(2), s(3));
        C2 = chamber(P, p.V, 1e-3, s(4), s(5), s(6));
        F_R = scale_convection(reservoir(P, S, p.p0, T0, x0, -r1(1), -r1(2), -r1(3), p.T0, x_R));
        F_r1 = [resistance_quadratic(p.dp_r, p.mdot_r, p.p0, pC1, r1(1), p.lam) / 1e-4
            scale_convection(two_port_convection(P, S, p.p0, T0, x0, pC1, T1, x1, r1(1), r1(2), r1(3), r1(4), r1(5)))];
        F_c1 = [chamber_port(P, C1, S, pC1, T1, x1, s(2), r1(1), r1(2), r1(3))
            chamber_port(P, C1, S, pC1, T2, x2, s(2), -r2(1), -r2(2), -r2(3))];
        F_r2 = [resistance_quadratic(p.dp_r, p.mdot_r, pC1, pC2, r2(1), p.lam) / 1e-4
            scale_convection(two_port_convection(P, S, pC1, T2, x2, pC2, T3, x3, r2(1), r2(2), r2(3), r2(4), r2(5)))];
        F_c2 = chamber_port(P, C2, S, pC2, T3, x3, s(5), r2(1), r2(2), r2(3));
        F = [F_R; F_r1; F_c1; F_r2; F_c2];
        out.C1 = C1;
        out.C2 = C2;
        out.r1 = r1;
        out.r2 = r2;
    end

    function ds = rhs(t, s)
        [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        [~, out] = algebra(z, s, t);
        % 체적실 1: 상수 원천 (수증기, 대기 온도).
        [w1, E1] = moisture_inflow(P, p.M1, P.T_atm, s(2), false);
        % 체적실 2: 입력 원천 M = u1, T = clamp(u2, T_min, T_max), 액체에서 증발.
        T_moisture = min(max(signal(2, t), T_min), T_max);
        [w2, E2] = moisture_inflow(P, signal(1, t), T_moisture, s(5), true);
        d1 = chamber_rates(P, p.V, out.C1, s(1), s(2), s(3), out.r1(1) - out.r2(1) + w1, out.r1(2) - out.r2(2) + E1, ...
            out.r1(3) - out.r2(3) + w1);
        d2 = chamber_rates(P, p.V, out.C2, s(4), s(5), s(6), out.r2(1) + w2, out.r2(2) + E2, out.r2(3) + w2);
        ds = [d1; d2];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16; 1e-6; 1e-11; 1e-16]);
z_start = z;
s0 = [p.p_init; p.T_init; x_init; p.p_init; p.T_init; x_init];
[t, X] = ode89(@rhs, times, s0, options);
z = z_start;
J = [];
y = zeros(numel(t), 20);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, out] = algebra(z, X(i, :)', t(i));
    y(i, :) = [out.C1.cond, out.C1.F, out.C2.cond, out.C2.F];
end
end

%% 059f 관과 기계 변환기

function G = pipe_geometry(L, S, Dh)
% 관 매개변수 (Simscape Pipe (MA) 기본값: L_add 0.1 m, ε 15e-6 m, Re 2000/4000, f_s 64, Nu_lam 3.66).
G = struct('L', L, 'S', S, 'Dh', Dh, 'L_add', 0.1, 'eps', 15e-6, 'Re_lam', 2000, 'Re_tur', 4000, ...
    'f_s', 64, 'Nu_lam', 3.66, 'tau', 1e-3);
G.V = S * L;
G.S_H = 4 * S * L / Dh;
G.L_conv = min(L, 3 * sqrt(4 * S / pi));
end

function [cp, mu, k, Pr] = pipe_properties(P, T, x)
% c_p (질량분율 혼합)와 수송 물성 μ, k, Pr (몰분율 혼합, 끝값 외삽).
cp = specific_heat(P, T, x);
y = x * P.R_w / gas_constant(P, x);
mix = @(ta, tw) (1 - y) * lookup_nearest(P.T, ta, T) + y * lookup_nearest(P.T, tw, T);
mu = mix(P.mu_a, P.mu_w);
k = mix(P.k_a, P.k_w);
Pr = mix(P.Pr_a, P.Pr_w);
end

function dp = pipe_friction(G, mdot, rho, mu)
% Simscape pipe_friction: 층류 f_s, 난류 Haaland, Re_lam~Re_tur blend. 유효 길이 (L + L_add)/2.
Le = (G.L + G.L_add) / 2;
Re = abs(mdot) * G.Dh / (G.S * mu);
f = 1 / (-1.8 * log10(6.9 / max(Re, 1) + (G.eps / G.Dh / 3.7)^1.11))^2;
lam = mdot * mu * G.f_s * Le / (2 * rho * G.Dh^2 * G.S);
tur = mdot * abs(mdot) * f * Le / (2 * rho * G.Dh * G.S^2);
dp = blend(lam, tur, G.Re_lam, G.Re_tur, Re);
end

function [Q, NTU] = pipe_convection(G, mdot, T_in, T_wall, cp, mu, k, Pr)
% Simscape pipe_convection (ṁ ≥ 0): Gnielinski, NTU ≤ 30.
Re = abs(mdot) * G.Dh / (G.S * mu);
Re_l = max(Re, 1000);
f = 1 / (-1.8 * log10(6.9 / Re_l + (G.eps / G.Dh / 3.7)^1.11))^2;
den = max(1 + 12.7 * sqrt(f / 8) * (Pr^(2 / 3) - 1), 1e-6);
Nu = blend(G.Nu_lam, f / 8 * (Re_l - 1000) * Pr / den, G.Re_lam, G.Re_tur, Re);
hc = Nu * k / G.Dh;
if hc * G.S_H <= abs(mdot) * cp * 30
    NTU = hc * G.S_H / (abs(mdot) * cp);
else
    NTU = 30;
end
Q = mdot * cp * (T_wall - T_in) * (1 - exp(-NTU));
end

function x_ag = dry_fraction(x)
% 건공기 분율의 보호 꼴 (x_ag_min = 0.01).
x_ag = 1 - x;
if x_ag < 0.01
    x_ag = 0.01 * exp((max(x_ag, -0.1) - 0.01) / 0.01);
end
end

function [Q, w_conv, Phi_conv] = pipe_heat(P, G, wall_cond, p_I, T_I, x_I, mA, mB, TA, xA, TB, xB, T_H)
% 벽에서 관으로 들어가는 열 Q_H와 벽 응결 (ṁ_w,conv, Φ_d,conv). 정방향은 A 절점, 역방향은 B 절점 상태로 들어온다.
[cp_I, mu_I, k_I, Pr_I] = pipe_properties(P, T_I, x_I);
[cp_A, mu_A, k_A, Pr_A] = pipe_properties(P, TA, xA);
[cp_B, mu_B, k_B, Pr_B] = pipe_properties(P, TB, xB);
m_avg = (mA - mB) / 2;
[Q_AB, NTU_AB] = pipe_convection(G, max(m_avg, 0), TA, T_H, (cp_A + cp_I) / 2, (mu_A + mu_I) / 2, (k_A + k_I) / 2, (Pr_A + Pr_I) / 2);
[Q_BA, NTU_BA] = pipe_convection(G, -min(m_avg, 0), TB, T_H, (cp_B + cp_I) / 2, (mu_B + mu_I) / 2, (k_B + k_I) / 2, (Pr_B + Pr_I) / 2);
Q_cond = k_I * G.S_H / G.Dh * (T_H - T_I);
if ~wall_cond
    Q = Q_AB + Q_BA + Q_cond;
    w_conv = 0;
    Phi_conv = 0;
    return
end
ratio = vapor_pressure_ratio(P, p_I, T_H);
if ratio >= 1
    x_ws = P.R_a / (P.R_a + P.R_w * (ratio - 1));
else
    x_ws = 1;
end
HR_s = (1 - dry_fraction(x_ws)) / dry_fraction(x_ws);
hbar = @(T, HR) lookup_linear(P.T, P.h_a, T) + HR * (lookup_linear(P.T, P.h_w, T) + P.h_vap_ref);
Q_comb = 0;
w_conv = 0;
inlets = {mA, TA, xA, NTU_AB; mB, TB, xB, NTU_BA};
for j = 1:2
    [m, T_in, x_in, NTU] = inlets{j, :};
    HR_in = (1 - dry_fraction(x_in)) / dry_fraction(x_in);
    HR_wall = min(HR_in, HR_s);
    m_ag = max(dry_fraction(x_in) * m, 0);
    Q_comb = Q_comb + m_ag * (hbar(T_H, HR_wall) - hbar(T_in, HR_in)) * (1 - exp(-NTU));
    w_conv = w_conv + m_ag * (HR_in - HR_wall) * (1 - exp(-NTU));
end
h_d_wall = lookup_linear(P.T, P.h_w, T_H) - lookup_linear(P.T, P.h_vap, T_H);
Q = Q_comb + w_conv * (h_d_wall + P.h_vap_ref) + Q_cond;
Phi_conv = w_conv * h_d_wall;
end

function F = pipe_port(P, G, s, pn, Tn, xn, u)
% 관 포트 하나의 식 6개. s = 관 상태 [p_I T_I x_I], 절점 (pn, Tn, xn), u = [ṁ Φ ṁ_w p_X p_ch T_XI] (들어가는 쪽이 양).
p_I = s(1); T_I = s(2); x_I = s(3);
m = u(1); pX = u(4); pch = u(5); TXI = u(6);
R = gas_constant(P, x_I);
rho = p_I / (R * T_I);
[~, mu] = pipe_properties(P, T_I, x_I);
cp_X = specific_heat(P, TXI, x_I);
gamma = cp_X / (cp_X - R);
m_ch = -sqrt(max(0, gamma * pch^2 / R / TXI)) * G.S;
dv = max((T_I / p_I - TXI / pX) * R * m / G.S, 0);
Dp_ch = pch - p_I;
Dp = blend(pn - p_I, Dp_ch, 0.99 * abs(Dp_ch), abs(Dp_ch), -(pn - p_I));
ht_I = inner_total_enthalpy(P, p_I, T_I, x_I, m, G.S);
F = [(pX - p_I - dv * m / G.S - pipe_friction(G, m, rho, mu)) / 1e2
    scale_convection(convection(P, G.S, pn, Tn, xn, m, u(2), u(3), ht_I, fraction(x_I), G.L_conv))
    (pX - p_I - Dp) / 1e2
    (Dp_ch - dv * min(m, 0) / G.S - pipe_friction(G, m_ch, rho, mu)) / 1e2
    (enthalpy(P, TXI, x_I) + (R * TXI / pX)^2 * (m / G.S)^2 / 2 - ht_I) / 1e3];
end

function [ds, out] = pipe_rates(P, G, wall_cond, s, uA, uB, Q, nodeA, nodeB, T_H, source)
% 관의 (ṗ, Ṫ, ẋ_w)와 출력 [W, F]. source = [ṁ_w,S, Φ_S].
C = chamber(P, G.V, G.tau, s(1), s(2), s(3));
[~, w_conv, Phi_conv] = pipe_heat(P, G, wall_cond, s(1), s(2), s(3), uA(1), uB(1), nodeA(1), nodeA(2), nodeB(1), nodeB(2), T_H);
ds = chamber_rates(P, G.V, C, s(1), s(2), s(3), uA(1) + uB(1) + source(1) - w_conv, ...
    uA(2) + uB(2) + Q + source(2) - Phi_conv, uA(3) + uB(3) + source(1) - w_conv);
out = [C.cond + w_conv, C.F];
end

function [t, y] = solve_ma6(spec, rel_tol)
% 관 둘 (MA6). z = [T0 x0 | A1 6 | p1 T1 x1 | B1 6 | A2 6 | B2 6 | T2 x2 | T_h1 T_h2] (33).
p = spec.p;
P = air_properties(struct());
S = p.area_port;
G1 = pipe_geometry(p.L1, S, p.Dh);
G2 = pipe_geometry(p.L2, S, p.Dh);
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
x_out = humidity_from_relative(P, P.p_atm, P.T_atm, 0.5);
x_init = humidity_from_relative(P, p.p_init, p.T_init, p.RH_init);
[w2, E2] = moisture_inflow(P, p.M2, P.T_atm, 0, false);
port0 = [0; 0; 0; 101325; 5e4; 300];
z = [300; 0.013; port0; 101325; 300; 0.013; port0; port0; port0; 300; 0.013; 290; 300];
port_typ = [1e-4; 1; 1e-6; 1e4; 1e4; 1];
typical = [1; 1e-3; port_typ; 1e4; 1; 1e-3; port_typ; port_typ; port_typ; 1; 1e-3; 1; 1];
J = [];

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); uA1 = z(3:8); p1 = z(9); T1 = z(10); x1 = z(11);
        uB1 = z(12:17); uA2 = z(18:23); uB2 = z(24:29); T2 = z(30); x2 = z(31); Th1 = z(32); Th2 = z(33);
        p0 = signal(1, t);
        s1 = s(1:3); s2 = s(4:6); Tm = s(7);
        [Q1] = pipe_heat(P, G1, true, s1(1), s1(2), s1(3), uA1(1), uB1(1), T0, x0, T1, x1, Th1);
        % 저장조의 비습도는 지금 압력에서 상대 습도로 계산한다.
        x_in = humidity_from_relative(P, p0, p.T0, p.RH0);
        [Q2] = pipe_heat(P, G2, false, s2(1), s2(2), s2(3), uA2(1), uB2(1), T1, x1, T2, x2, Th2);
        F = [scale_convection(reservoir(P, S, p0, T0, x0, -uA1(1), -uA1(2), -uA1(3), p.T0, x_in))
            pipe_port(P, G1, s1, p0, T0, x0, uA1)
            (uB1(1) + uA2(1)) / 1e-4
            (uB1(2) + uA2(2)) / 1e2
            (uB1(3) + uA2(3)) / 1e-6
            pipe_port(P, G1, s1, p1, T1, x1, uB1)
            pipe_port(P, G2, s2, p1, T1, x1, uA2)
            pipe_port(P, G2, s2, P.p_atm, T2, x2, uB2)
            scale_convection(reservoir(P, S, P.p_atm, T2, x2, -uB2(1), -uB2(2), -uB2(3), P.T_atm, x_out))
            ((Tm - Th1) / p.R_th - Q1)
            Q2];
        % 뉴턴 시험점에서 비습도 미지수가 음이 되면 Pr^(2/3) 등이 복소수가 된다. 그 시험점은 버린다 (NaN).
        if ~isreal(F)
            F = nan(size(F));
        end
        out.Q1 = (Tm - Th1) / p.R_th;
        out.uA1 = uA1; out.uB1 = uB1; out.uA2 = uA2; out.uB2 = uB2;
        out.n0 = [T0 x0]; out.n1 = [T1 x1]; out.n2 = [T2 x2]; out.Th = [Th1 Th2];
    end

    function [ds, y_out] = rates(t, s, z)
        [~, out] = algebra(z, s, t);
        [d1, o1] = pipe_rates(P, G1, true, s(1:3), out.uA1, out.uB1, out.Q1, out.n0, out.n1, out.Th(1), [0 0]);
        [d2, o2] = pipe_rates(P, G2, false, s(4:6), out.uA2, out.uB2, 0, out.n1, out.n2, out.Th(2), [w2 E2]);
        ds = [d1; d2; -out.Q1 / (p.m_th * p.c_th)];
        y_out = [o1, o2];
    end

    function ds = rhs(t, s)
        [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        ds = rates(t, s, z);
    end

times = linspace(0, spec.t_end, spec.n_out);
% 시작 걸음을 작게 준다: 시작 압력이 입구와 달라 처음 몇 ms가 빠르다. 큰 첫 걸음의 시험 상태는 대수 해가 없다.
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16; 1e-6; 1e-11; 1e-16; 1e-11], 'InitialStep', 1e-6);
z_start = z;
s0 = [p.p_init; p.T_init; x_init; p.p_init; p.T_init; x_init; p.Tm0];
[t, X] = ode89(@rhs, times, s0, options);
z = z_start;
J = [];
y = zeros(numel(t), 20);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, y(i, :)] = rates(t(i), X(i, :)', z);
end
end

function dx = volume_rates(P, V, C, p, T, x, mdot, Phi, mdot_w, dV)
% 체적이 바뀌는 습공기 체적 (기계 변환기): 질량 식에 ρ dV/dt, 에너지 식에 p dV/dt (Simscape 식 그대로).
m_tot = mdot - C.cond;
w_tot = mdot_w - C.cond;
E_tot = Phi - C.cond * C.h_d;
dT = (E_tot - p * dV - C.u_a * m_tot - (C.u_w - C.u_a) * w_tot) / ((C.cp / C.R - 1) * p / T * V);
dp = ((P.R_a / C.R * m_tot - (P.R_a - P.R_w) / C.R * w_tot - C.rho * dV) * C.R * T / V) + dT * p / T;
dxw = (w_tot - x * m_tot) / (C.rho * V);
dx = [dp; dT; dxw];
end

function [t, y] = solve_ma7(spec, rel_tol)
% 기계 변환기 둘 (MA7). 상태 [p1 T1 x1 d v | p2 T2 x2 | T_m | ω]. z = [T0 x0 | 저항 1 5 | T1 x1 | 저항 2 5 | T2 x2] (16).
% 회전 변환기 (음 방향, 각도 입력): 체적은 입력 각도로 V = V_dead − D θ(t)이지만, 체적 변화율은 축의 각속도로
% dV/dt = −D ω다 (Simscape 식 그대로). 축: J dω/dt = D (p_env − p_2) − c_r ω (작업 059c GC1과 같음).
p = spec.p;
P = air_properties(struct());
S = p.area_port;
signal = @(k, t) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * t + spec.inputs(k, 4)) + spec.inputs(k, 2);
% 각도 입력의 시간 미분.
x1_init = humidity_from_relative(P, p.p10, p.T10, p.RH10);
x2_init = humidity_from_relative(P, p.p20, p.T20, p.RH20);
[w2, E2] = moisture_inflow(P, p.M2, P.T_atm, 0, false);
h0 = enthalpy(P, 300, 0.01);
z = [310; 0.01; 1e-4; 30; 1e-6; h0; 0.01; 300; 0.01; 1e-4; 3; 1e-6; h0; 0.01; 310; 0.01];
typical = [1; 1e-3; 1e-5; 1; 1e-7; 1e4; 1e-3; 1; 1e-3; 1e-5; 1; 1e-7; 1e4; 1e-3; 1; 1e-3];
J = [];
volume_2 = @(t) p.V2 - p.D * signal(4, t);

    function [F, out] = algebra(z, s, t)
        T0 = z(1); x0 = z(2); r1 = z(3:7); T1 = z(8); x1 = z(9); r2 = z(10:14); T2 = z(15); x2 = z(16);
        p0 = signal(1, t);
        x_R = humidity_from_relative(P, p0, p.T0, p.RH0);
        V1 = p.V1 + p.S * s(4);
        C1 = chamber(P, V1, 1e-3, s(1), s(2), s(3));
        C2 = chamber(P, volume_2(t), 1e-3, s(6), s(7), s(8));
        F = [scale_convection(reservoir(P, S, p0, T0, x0, -r1(1), -r1(2), -r1(3), p.T0, x_R))
            resistance_quadratic(p.dp_r, p.mdot_r, p0, s(1), r1(1), p.lam) / 1e-4
            scale_convection(two_port_convection(P, S, p0, T0, x0, s(1), T1, x1, r1(1), r1(2), r1(3), r1(4), r1(5)))
            chamber_port(P, C1, S, s(1), T1, x1, s(2), r1(1) - r2(1), r1(2) - r2(2), r1(3) - r2(3))
            resistance_quadratic(p.dp_r, p.mdot_r, s(1), s(6), r2(1), p.lam) / 1e-4
            scale_convection(two_port_convection(P, S, s(1), T1, x1, s(6), T2, x2, r2(1), r2(2), r2(3), r2(4), r2(5)))
            chamber_port(P, C2, S, s(6), T2, x2, s(7), r2(1), r2(2), r2(3))];
        out.C1 = C1; out.C2 = C2; out.V1 = V1; out.r1 = r1; out.r2 = r2;
    end

    function ds = rhs(t, s)
        [z, J] = newton(@(zz) algebra(zz, s, t), z, typical, J);
        [~, out] = algebra(z, s, t);
        % 병진: 접면 속도 v, 체적 변화 S v, 질량 m dv/dt = S (p_I − p_atm) − k (d − d0) − c v.
        [w1, E1] = moisture_inflow(P, signal(2, t), min(max(signal(3, t), 216.6), 623.15), s(2), false);
        Q = (s(9) - s(2)) / p.R_th;
        d1 = volume_rates(P, out.V1, out.C1, s(1), s(2), s(3), out.r1(1) - out.r2(1) + w1, ...
            out.r1(2) - out.r2(2) + Q + E1, out.r1(3) - out.r2(3) + w1, p.S * s(5));
        dv = (p.S * (s(1) - P.p_atm) - p.k * (s(4) - p.x0) - p.c * s(5)) / p.m;
        % 회전: V = V2 − D θ(t), dV/dt = −D ω.
        w = s(10);
        d2 = volume_rates(P, volume_2(t), out.C2, s(6), s(7), s(8), out.r2(1) + w2, out.r2(2) + E2, out.r2(3) + w2, ...
            -p.D * w);
        dw = (p.D * (p.p_env - s(6)) - p.cr * w) / p.J;
        ds = [d1(1); d1(2); d1(3); s(5); dv; d2; -Q / (p.m_th * p.c_th); dw];
    end

times = linspace(0, spec.t_end, spec.n_out);
options = odeset('RelTol', rel_tol, 'AbsTol', [1e-6; 1e-11; 1e-16; 1e-14; 1e-12; 1e-6; 1e-11; 1e-16; 1e-11; 1e-12]);
z_start = z;
s0 = [p.p10; p.T10; x1_init; p.x0; 0; p.p20; p.T20; x2_init; p.Tm0; 0];
[t, X] = ode89(@rhs, times, s0, options);
z = z_start;
J = [];
y = zeros(numel(t), 20);
for i = 1:numel(t)
    [z, J] = continued_newton(@algebra, z, typical, J, t, X, i);
    [~, out] = algebra(z, X(i, :)', t(i));
    y(i, :) = [out.C1.cond, out.C1.F, out.C2.cond, out.C2.F];
end
end
