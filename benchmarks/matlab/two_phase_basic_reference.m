function two_phase_basic_reference(output_folder, names, rel_tol)
% 작업 059g1: 2상 유체 기본 망 시험 모델의 독립 기준해 (ode89, 기본 RelTol 1e-13)를 CSV로 쓴다.
% 사용: two_phase_basic_reference() -> benchmarks/data/reference_two_phase_basic_<이름>.csv
% 식은 Nuri 코드와 따로, Simscape 2상 유체 블록 설명의 꼴로 손으로 세웠다.
% - 물성: benchmarks/data/two_phase_water_tables.csv의 표를 griddedInterpolant (ũ × p, 선형)로 읽는다.
%   액체 표 (ũ = −1…0)와 증기 표 (ũ = 1…2)를 한 격자로 이으면 0 < ũ < 1 구간이 혼합물의 선형 보간이 된다.
% - 밀도 미분표: MATLAB 함수 simscape.library.two_phase_fluid.densityDerivatives (MPa, kJ 단위)로 만든다.
%   Nuri의 Julia 이식과 따로 만든 표다.
% - 포트 대류: Φ/M = (1 + ṁ/M)/2 · ht_in − (1 − ṁ/M)/2 · ht_I, M = √(ṁ² + 4 G²), G² = q_rev S² / (2 v(ũ = 0.5, p)),
%   ht_in = u + p v + v |v| (ṁ/S)² / 2.
% - 유동 저항과 국부 조임 (Bernoulli)은 Δp = f(ṁ) 꼴의 잔차로 둔다 (Nuri는 역함수 꼴로 푼다).
% - 체적실: dm/dt = Σṁ, m du/dt = ΣΦ + Q − Σṁ u, (∂ρ/∂p ṗ + ∂ρ/∂u u̇) V = Σṁ + (m − V/v)/τ.
% - 059g3 원천: 압력 원천 p_B − p_A = Δp, 유량 원천 ṁ_A = 지정값 또는 V/v_out. 두 포트 대류가 ht_I를 같이 쓰고
%   Φ_A + Φ_B + P = 0이다. 등엔트로피 일률은 s(u_outB, p_B) = s(u_inA, p_A), s(u_outA, p_A) = s(u_inB, p_B),
%   ht(u_out, p) = ht_I, P = ṁ (ht_I − ht(u_inA, p_A)) (ṁ ≥ 0), −ṁ (ht_I − ht(u_inB, p_B)) (ṁ < 0)다.
% - 대수 미지수 (절점 u, 흐름 ṁ, 공유 ht_I)는 매 상태 미분 계산에서 뉴턴 (유한 차분 야코비안)으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'TP1', 'TP2', 'TP3', 'TP4', 'TP5', 'TP6', 'TP7'};
end
% rel_tol: ode89 상대 허용 오차. 기본값 1e-13이 기록용이고, 더 큰 값은 빠른 점검용이다.
if nargin < 3 || isempty(rel_tol)
    rel_tol = 1e-13;
end
fluid = load_fluid();
for k = 1:numel(names)
    spec = two_phase_basic_models(names{k});
    switch names{k}
        case 'TP1'
            [t, y] = solve_tp1(spec, fluid, rel_tol);
        case 'TP2'
            [t, y] = solve_tp2(spec, fluid, rel_tol);
        case 'TP4'
            [t, y] = solve_tp4(spec, fluid, rel_tol);
        case 'TP5'
            [t, y] = solve_tp5(spec, fluid, rel_tol);
        case 'TP6'
            [t, y] = solve_tp6(spec, fluid, rel_tol);
        case 'TP7'
            [t, y] = solve_tp7(spec, fluid, rel_tol);
        case 'TP3'
            % 059g2: TP2 해의 절점 n2 값 (출력 4 = p₂, 6 = u₂)에서 물성 센서 값을 따로 계산한다.
            [t, y] = solve_tp2(two_phase_basic_models('TP2'), fluid, rel_tol);
            sensors = zeros(numel(t), 23);
            for row = 1:numel(t)
                sensors(row, :) = property_sensors(fluid, y(row, 4), y(row, 6));
            end
            y = [y, sensors];
    end
    file_id = fopen(fullfile(output_folder, ['reference_two_phase_basic_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    data = [t(:), y];
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

%% 물성

function fluid = load_fluid()
% 표 CSV를 읽어 보간기와 밀도 미분표를 만든다. 모든 값은 SI 단위다.
data = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'two_phase_water_tables.csv'));
liquid = data(data(:, 1) == 1, :);
vapor = data(data(:, 1) == 2, :);
liquid_rows = max(liquid(:, 2));
vapor_rows = max(vapor(:, 2));
columns = max(liquid(:, 3));
first = liquid(liquid(:, 2) == 1, :);
fluid.p = first(:, 5);
fluid.u_sat_liq = first(:, 12);
fluid.u_sat_vap = first(:, 13);
fluid.u_min = 0;
fluid.u_max = 3.6e6;
fluid.p_atm = 101325;
fluid.q_rev = 0.01;
fluid.transition_range = 0.1;
fluid.sat_liq = griddedInterpolant(fluid.p, fluid.u_sat_liq, 'linear', 'linear');
fluid.sat_vap = griddedInterpolant(fluid.p, fluid.u_sat_vap, 'linear', 'linear');
fluid.unorm_liq = liquid(1:liquid_rows, 4);
fluid.unorm_vap = vapor(1:vapor_rows, 4);
unorm = [fluid.unorm_liq; fluid.unorm_vap];
v_liq = reshape(liquid(:, 6), liquid_rows, columns);
v_vap = reshape(vapor(:, 6), vapor_rows, columns);
T_liq = reshape(liquid(:, 8), liquid_rows, columns);
T_vap = reshape(vapor(:, 8), vapor_rows, columns);
fluid.v = griddedInterpolant({unorm, fluid.p}, [v_liq; v_vap], 'linear', 'linear');
fluid.v_nearest = griddedInterpolant({unorm, fluid.p}, [v_liq; v_vap], 'linear', 'nearest');
fluid.T = griddedInterpolant({unorm, fluid.p}, [T_liq; T_vap], 'linear', 'linear');
fluid.T_nearest = griddedInterpolant({unorm, fluid.p}, [T_liq; T_vap], 'linear', 'nearest');
% 059g2 센서용: 엔트로피 (선형 외삽), 수송 물성 (끝값 외삽), 포화 행의 온도 (포화 압력을 거꾸로 읽는다).
s_liq = reshape(liquid(:, 7), liquid_rows, columns);
s_vap = reshape(vapor(:, 7), vapor_rows, columns);
fluid.s = griddedInterpolant({unorm, fluid.p}, [s_liq; s_vap], 'linear', 'linear');
transport_columns = [9 10 11];
transport_names = {'nu', 'k', 'Pr'};
for j = 1:3
    liquid_table = reshape(liquid(:, transport_columns(j)), liquid_rows, columns);
    vapor_table = reshape(vapor(:, transport_columns(j)), vapor_rows, columns);
    fluid.(transport_names{j}) = griddedInterpolant({unorm, fluid.p}, [liquid_table; vapor_table], 'linear', 'nearest');
end
fluid.T_sat_liq_row = T_liq(end, :)';
fluid.T_sat_vap_row = T_vap(1, :)';
fluid.p_crit = 22.064e6;
unorm_mix = (0:49)' / 49;
[du_liq, du_vap, du_mix, dp_liq, dp_vap, dp_mix] = simscape.library.two_phase_fluid.densityDerivatives( ...
    fluid.unorm_liq, fluid.unorm_vap, unorm_mix, fluid.p / 1e6, 22.064, v_liq, v_vap, ...
    fluid.u_sat_liq / 1e3, fluid.u_sat_vap / 1e3, fluid.u_min / 1e3, fluid.u_max / 1e3);
% 단위 바꿈: ∂ρ/∂u [(kg/m³)/(kJ/kg)] -> [(kg/m³)/(J/kg)], ∂ρ/∂p [(kg/m³)/MPa] -> [(kg/m³)/Pa].
fluid.du_liq = griddedInterpolant({fluid.unorm_liq, fluid.p}, du_liq / 1e3, 'linear', 'linear');
fluid.du_vap = griddedInterpolant({fluid.unorm_vap, fluid.p}, du_vap / 1e3, 'linear', 'linear');
fluid.du_mix = griddedInterpolant({unorm_mix, fluid.p}, du_mix / 1e3, 'linear', 'linear');
fluid.dp_liq = griddedInterpolant({fluid.unorm_liq, fluid.p}, dp_liq / 1e6, 'linear', 'linear');
fluid.dp_vap = griddedInterpolant({fluid.unorm_vap, fluid.p}, dp_vap / 1e6, 'linear', 'linear');
fluid.dp_mix = griddedInterpolant({unorm_mix, fluid.p}, dp_mix / 1e6, 'linear', 'linear');
end

function values = property_sensors(fluid, p, u)
% 059g2 물성 센서 묶음의 출력 23개 (two_phase_basic_models.m의 property_sensor_blocks 순서).
% Simscape 센서 설명의 식: 포화 T_sat = T(ũ = 0 또는 1, p), 포화 압력은 T(ũ, p)를 포화 행 T_sat(p_j)에서 거꾸로 읽음,
% h = u + p v, ρ = 1/v, μ = ν/v, 건도 clamp(ũ, 0, 1), 기공률 v_v ũ/(v_l + (v_v − v_l) ũ).
unorm = normalized_energy(fluid, u, p);
T_l = fluid.T(0, p);
T_v = fluid.T(1, p);
T = fluid.T(unorm, p);
p_l = interp1(fluid.T_sat_liq_row, fluid.p, T, 'linear', 'extrap');
p_v = interp1(fluid.T_sat_vap_row, fluid.p, T, 'linear', 'extrap');
v_l = fluid.v(0, p);
v_v = fluid.v(1, p);
[u_l, u_v] = saturation_energies(fluid, p);
h_l = u_l + p * v_l;
h_v = u_v + p * v_v;
v = fluid.v(unorm, p);
nu = fluid.nu(unorm, p);
if p >= fluid.p_crit
    quality = -1;
    void_fraction = -1;
else
    quality = min(max(unorm, 0), 1);
    if unorm <= 0
        void_fraction = 0;
    elseif unorm >= 1
        void_fraction = 1;
    else
        void_fraction = v_v * unorm / (v_l + (v_v - v_l) * unorm);
    end
end
values = [T_l, T_v, p_l, p_v, h_l, h_v, 1 / v_l, 1 / v_v, u_l, u_v, v_l, v_v, ...
    T, u + p * v, 1 / v, v, fluid.s(unorm, p), nu / v, nu, fluid.k(unorm, p), fluid.Pr(unorm, p), quality, void_fraction];
end

function [u_liq, u_vap] = saturation_energies(fluid, p)
% 포화 액체와 포화 증기의 비내부 에너지 [J/kg]: p 격자에서 선형 보간 (선형 외삽).
u_liq = fluid.sat_liq(p);
u_vap = fluid.sat_vap(p);
end

function unorm = normalized_energy(fluid, u, p)
% 정규화 내부 에너지 ũ: 액체 −1…0, 혼합물 0…1, 증기 1…2.
[u_liq, u_vap] = saturation_energies(fluid, p);
if u <= u_liq
    unorm = (u - fluid.u_min) / (u_liq - fluid.u_min) - 1;
elseif u >= u_vap
    unorm = (u - fluid.u_max) / (fluid.u_max - u_vap) + 2;
else
    unorm = (u - u_liq) / (u_vap - u_liq);
end
end

function u = energy_from_unorm(fluid, unorm, p)
% ũ에서 비내부 에너지 [J/kg]로 되돌린다.
[u_liq, u_vap] = saturation_energies(fluid, p);
if unorm <= 0
    u = (unorm + 1) * (u_liq - fluid.u_min) + fluid.u_min;
elseif unorm >= 1
    u = (unorm - 2) * (fluid.u_max - u_vap) + fluid.u_max;
else
    u = unorm * (u_vap - u_liq) + u_liq;
end
end

function v = specific_volume(fluid, u, p)
v = fluid.v(normalized_energy(fluid, u, p), p);
end

function v = specific_volume_nearest(fluid, u, p)
v = fluid.v_nearest(normalized_energy(fluid, u, p), p);
end

function T = temperature(fluid, u, p)
T = fluid.T(normalized_energy(fluid, u, p), p);
end

function unorm = unorm_from_temperature(fluid, T, p)
% 온도 지정: p에서 액체 열과 증기 열의 T(ũ)를 거꾸로 읽는다. 둘 사이는 포화 온도 사이의 선형 보간이다.
T_liq = fluid.T_nearest(fluid.unorm_liq, p * ones(size(fluid.unorm_liq)));
T_vap = fluid.T_nearest(fluid.unorm_vap, p * ones(size(fluid.unorm_vap)));
if T <= T_liq(end)
    unorm = interp1(T_liq, fluid.unorm_liq, T, 'linear', 'extrap');
elseif T >= T_vap(1)
    unorm = interp1(T_vap, fluid.unorm_vap, T, 'linear', 'extrap');
else
    unorm = (T - T_liq(end)) / (T_vap(1) - T_liq(end));
end
end

function u = energy_from_superheating(fluid, superheat, p)
T_vap = fluid.T_nearest(fluid.unorm_vap, p * ones(size(fluid.unorm_vap)));
unorm = interp1(T_vap, fluid.unorm_vap, T_vap(1) + superheat, 'linear', 'extrap');
u = energy_from_unorm(fluid, unorm, p);
end

function u = energy_from_enthalpy(fluid, h, p)
% 엔탈피 지정: h(ũ) = u(ũ) + p v(ũ)를 액체 열과 증기 열에서 거꾸로 읽는다.
[u_liq, u_vap] = saturation_energies(fluid, p);
h_liq = (fluid.unorm_liq + 1) * (u_liq - fluid.u_min) + fluid.u_min + p * fluid.v_nearest(fluid.unorm_liq, p * ones(size(fluid.unorm_liq)));
h_vap = (fluid.unorm_vap - 2) * (fluid.u_max - u_vap) + fluid.u_max + p * fluid.v_nearest(fluid.unorm_vap, p * ones(size(fluid.unorm_vap)));
if h <= h_liq(end)
    unorm = interp1(h_liq, fluid.unorm_liq, h, 'linear', 'extrap');
elseif h >= h_vap(1)
    unorm = interp1(h_vap, fluid.unorm_vap, h, 'linear', 'extrap');
else
    unorm = (h - h_liq(end)) / (h_vap(1) - h_liq(end));
end
u = energy_from_unorm(fluid, unorm, p);
end

function u = energy_from_void_fraction(fluid, alpha, p)
% 기공률 지정: x = (α / v_g) / ((1 − α) / v_l + α / v_g).
v_l = fluid.v(0, p);
v_g = fluid.v(1, p);
quality = alpha / v_g / ((1 - alpha) / v_l + alpha / v_g);
u = energy_from_unorm(fluid, quality, p);
end

%% 흐름 식

function Phi = convection(fluid, mdot, p, u, ht_I, area)
% 포트로 들어가는 에너지 흐름 [W]. mdot [kg/s]는 부품으로 들어가는 방향이 양이다.
v_in = specific_volume(fluid, u, p);
ht_in = u + p * v_in + v_in * abs(v_in) * (mdot / area)^2 / 2;
v_mix = fluid.v_nearest(0.5, p);
G_squared = fluid.q_rev / v_mix * area^2 / 2;
M = sqrt(mdot^2 + 4 * G_squared);
Phi = M * ((1 + mdot / M) / 2 * ht_in - (1 - mdot / M) / 2 * ht_I);
end

function residual = restriction_residual(fluid, mdot, p_A, u_A, p_B, u_B, area_R, area)
% 국부 조임 (Bernoulli, Cd 0.64, B_lam 0.999): p_A − p_B = ½ (ṁ / (Cd S_R)) w (1 − r²) K.
Cd = 0.64;
B_lam = 0.999;
ratio = area_R / area;
p_avg = abs(p_A + p_B) / 2;
dp_lam = p_avg * (1 - B_lam);
v_A = specific_volume_nearest(fluid, u_A, p_A);
v_B = specific_volume_nearest(fluid, u_B, p_B);
loss_ratio = (sqrt(1 - ratio^2 * (1 - Cd^2)) - Cd * ratio) / (sqrt(1 - ratio^2 * (1 - Cd^2)) + Cd * ratio);
velocity_lam_squared = 2 * dp_lam * abs(v_A + v_B) / 2;
if mdot > 0
    velocity = sqrt((mdot * v_A / Cd / area_R)^2 + velocity_lam_squared);
elseif mdot < 0
    velocity = sqrt((mdot * v_B / Cd / area_R)^2 + velocity_lam_squared);
else
    velocity = sqrt(velocity_lam_squared);
end
residual = p_A - p_B - 0.5 * (mdot / Cd / area_R) * velocity * (1 - ratio^2) * loss_ratio;
end

function residual = resistance_residual(fluid, mdot, p_A, u_A, p_B, u_B, dp_nominal, mdot_nominal, v_nominal)
% 유동 저항: v_nom > 0이면 Δp = K₁ ṁ √((ṁ v_in)² + (ṁ_lam v̄)²), 아니면 Δp = K₂ ṁ √(ṁ² + ṁ_lam²).
mdot_lam = 1e-3 * mdot_nominal;
if v_nominal > 0
    K1 = dp_nominal / v_nominal / mdot_nominal^2;
    v_A = specific_volume_nearest(fluid, u_A, p_A);
    v_B = specific_volume_nearest(fluid, u_B, p_B);
    v_avg = (v_A + v_B) / 2;
    if mdot > 0
        flow = sqrt((mdot * v_A)^2 + (mdot_lam * v_avg)^2);
    elseif mdot < 0
        flow = sqrt((mdot * v_B)^2 + (mdot_lam * v_avg)^2);
    else
        flow = mdot_lam * v_avg;
    end
    residual = p_A - p_B - K1 * mdot * flow;
else
    K2 = dp_nominal / mdot_nominal^2;
    residual = p_A - p_B - K2 * mdot * sqrt(mdot^2 + mdot_lam^2);
end
end

function ht = total_enthalpy(fluid, u, p, mdot, area)
% 상태 (u, p)의 총엔탈피: u + p v + v |v| (ṁ/S)² / 2 (v는 선형 외삽).
v = specific_volume(fluid, u, p);
ht = u + p * v + v * abs(v) * (mdot / area)^2 / 2;
end

function s = entropy(fluid, u, p)
% 비엔트로피 [J/(kg·K)] (선형 외삽).
s = fluid.s(normalized_energy(fluid, u, p), p);
end

function [residual, power] = isentropic_source(fluid, p_A, p_B, mdot, ht_I, w, area_A, area_B)
% 등엔트로피 일률의 내부 식 4개 (w = [u_outA u_outB u_inA u_inB])와 일률 P [W].
% 엔트로피 행은 300 K를 곱해 에너지 행과 크기를 맞춘다.
residual = [total_enthalpy(fluid, w(1), p_A, mdot, area_A) - ht_I
    total_enthalpy(fluid, w(2), p_B, mdot, area_B) - ht_I
    (entropy(fluid, w(2), p_B) - entropy(fluid, w(3), p_A)) * 300
    (entropy(fluid, w(1), p_A) - entropy(fluid, w(4), p_B)) * 300];
if mdot >= 0
    power = mdot * (ht_I - total_enthalpy(fluid, w(3), p_A, mdot, area_A));
else
    power = -mdot * (ht_I - total_enthalpy(fluid, w(4), p_B, mdot, area_B));
end
end

function ht = chamber_total_enthalpy(p_I, u_I, mass, volume, mdot, area)
% 체적실 포트의 나가는 흐름 총엔탈피: u + p V/m + (ṁ V / (m S))² / 2.
ht = u_I + p_I * volume / mass + (mdot * volume / mass / area)^2 / 2;
end

function [dp_dt, du_dt, dm_dt] = chamber_rates(fluid, p_I, u_I, rho, volume, tau, mdot_sum, Phi_sum)
% 체적실 상태 미분. ∂ρ/∂p와 ∂ρ/∂u는 액체–혼합물–증기 표를 ũ로 이어 붙인다 (전환 폭 0.1).
mass = rho * volume;
unorm = normalized_energy(fluid, u_I, p_I);
range = fluid.transition_range;
dp_rho = blend(blend(fluid.dp_liq(unorm, p_I), fluid.dp_mix(unorm, p_I), 0, range, unorm), fluid.dp_vap(unorm, p_I), 1 - range, 1, unorm);
du_rho = blend(blend(fluid.du_liq(unorm, p_I), fluid.du_mix(unorm, p_I), 0, range, unorm), fluid.du_vap(unorm, p_I), 1 - range, 1, unorm);
v_I = fluid.v(unorm, p_I);
correction = (mass - volume / v_I) / tau;
du_dt = (Phi_sum - mdot_sum * u_I) / mass;
dm_dt = mdot_sum;
dp_dt = ((mdot_sum + correction) / volume - du_rho * du_dt) / dp_rho;
end

function y = blend(y1, y2, x1, x2, x)
if x <= x1
    y = y1;
elseif x >= x2
    y = y2;
else
    s = (x - x1) / (x2 - x1);
    w = 3 * s^2 - 2 * s^3;
    y = (1 - w) * y1 + w * y2;
end
end

function [z, J] = newton(residual, z, scale, J)
% 대수 미지수 뉴턴 풀이. scale: 미지수의 크기 (유한 차분 걸음, 열 크기 맞춤, 수렴 판정에 쓴다).
% J: 앞 풀이의 야코비안 (크기 맞춤 꼴). 먼저 J를 그대로 쓰는 반복 (chord)을 하고,
% 수렴이 느리면 매 반복 야코비안을 다시 만드는 뉴턴으로 바꾼다.
if ~isempty(J)
    trial = z;
    for iteration = 1:8
        delta = -(J \ residual(trial)) .* scale;
        trial = trial + delta;
        if all(abs(delta) <= 1e-14 * max(abs(trial), scale))
            z = trial;
            return
        end
    end
end
for iteration = 1:60
    J = jacobian(residual, z, scale);
    delta = -(J \ residual(z)) .* scale;
    z = z + delta;
    if all(abs(delta) <= 1e-14 * max(abs(z), scale))
        return
    end
end
error('two_phase_basic_reference: Newton did not converge');
end

function J = jacobian(residual, z, scale)
% 유한 차분 야코비안. 열은 미지수 크기 scale로 맞춘다 (∂r/∂(z/scale)).
r = residual(z);
J = zeros(numel(r), numel(z));
for j = 1:numel(z)
    step = 1e-7 * max(abs(z(j)), scale(j));
    shifted = z;
    shifted(j) = shifted(j) + step;
    J(:, j) = (residual(shifted) - r) / step * scale(j);
end
end

%% TP1

function [t, y] = solve_tp1(spec, fluid, rel_tol)
p = spec.p;
amplitude = spec.inputs(1, 1);
bias = spec.inputs(1, 2);
frequency = spec.inputs(1, 3);
phase = spec.inputs(1, 4);
area_of = @(time) min(max(amplitude * sin(2 * pi * frequency * time + phase) + bias, 1e-10), p.S_max);
u_in = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.T0, p.p0), p.p0);
u_out = energy_from_unorm(fluid, unorm_from_temperature(fluid, 293.15, fluid.p_atm), fluid.p_atm);
u_c0 = energy_from_unorm(fluid, p.xc0, p.pc0);
rho_c0 = 1 / specific_volume(fluid, u_c0, p.pc0);
x0 = [p.pc0; u_c0; rho_c0; p.Tm0];
% 대수 미지수 z = [u0 u1 u2 u3 ṁ_R ht_R ṁ_F ht_F] (u3 = u4: 유량 센서 양쪽 절점).
scale = [1e6; 1e6; 1e6; 1e6; 1e-2; 1e6; 1e-2; 1e6];
z = [u_in; u_c0; u_c0; u_c0; 1e-2; u_in; 1e-2; u_c0];
J = [];
    function [r, out] = algebraic(time, x, z)
        p_I = x(1);
        u_I = x(2);
        mass = x(3) * p.V;
        u0 = z(1);
        u1 = z(2);
        u2 = z(3);
        u3 = z(4);
        mdot_R = z(5);
        ht_R = z(6);
        mdot_F = z(7);
        ht_F = z(8);
        S = p.area_port;
        % 저장조 n0 (나가는 흐름 ṁ_R), 조임 A–B, 체적실 A (들어오는 ṁ_R).
        Phi_res_in = convection(fluid, -mdot_R, p.p0, u0, u_in + p.p0 * specific_volume(fluid, u_in, p.p0) + (specific_volume(fluid, u_in, p.p0) * mdot_R / S)^2 / 2, S);
        Phi_RA = convection(fluid, mdot_R, p.p0, u0, ht_R, S);
        Phi_RB = convection(fluid, -mdot_R, p_I, u1, ht_R, S);
        Phi_CA = convection(fluid, mdot_R, p_I, u1, chamber_total_enthalpy(p_I, u_I, mass, p.V, mdot_R, S), S);
        % 체적실 B (나가는 ṁ_F), 저항 A–B, 대기 저장조 (들어오는 ṁ_F).
        Phi_CB = convection(fluid, -mdot_F, p_I, u2, chamber_total_enthalpy(p_I, u_I, mass, p.V, -mdot_F, S), S);
        Phi_FA = convection(fluid, mdot_F, p_I, u2, ht_F, S);
        Phi_FB = convection(fluid, -mdot_F, fluid.p_atm, u3, ht_F, S);
        v_out = specific_volume(fluid, u_out, fluid.p_atm);
        Phi_res_out = convection(fluid, mdot_F, fluid.p_atm, u3, u_out + fluid.p_atm * v_out + (v_out * mdot_F / S)^2 / 2, S);
        r = [Phi_res_in + Phi_RA
            restriction_residual(fluid, mdot_R, p.p0, u0, p_I, u1, area_of(time), S) / 1e5
            Phi_RA + Phi_RB
            Phi_RB + Phi_CA
            Phi_CB + Phi_FA
            resistance_residual(fluid, mdot_F, p_I, u2, fluid.p_atm, u3, p.dp, p.mdot, 0) / 1e5
            Phi_FA + Phi_FB
            Phi_FB + Phi_res_out];
        out = struct('Phi_C', Phi_CA + Phi_CB, 'mdot_C', mdot_R - mdot_F, 'Phi_F', -Phi_FB, 'mdot_F', mdot_F);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        T_I = temperature(fluid, x(2), x(1));
        Q = (x(4) - T_I) / p.R_th;
        [dp_dt, du_dt, dm_dt] = chamber_rates(fluid, x(1), x(2), x(3), p.V, p.tau, out.mdot_C, out.Phi_C + Q);
        dx = [dp_dt; du_dt; dm_dt / p.V; -Q / (p.m_th * p.c_th)];
    end
    function row = outputs(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        p_I = x(1);
        v3 = specific_volume(fluid, z(4), fluid.p_atm);
        T1 = temperature(fluid, z(2), p_I);
        T0 = temperature(fluid, z(1), p.p0);
        T2 = temperature(fluid, z(3), p_I);
        row = [out.mdot_F, out.mdot_F * v3, out.Phi_F, p_I, T1, z(2), p.p0 - p_I, T0 - T2, z(1) - z(3), p.p0 - fluid.p_atm];
    end
[z, J] = newton(@(w) algebraic(0, x0, w), z, scale, J);
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1; 300]);
[t, x] = ode89(@rates, t, x0, options);
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(t(k), x(k, :)');
end
end

%% TP2

function [t, y] = solve_tp2(spec, fluid, rel_tol)
p = spec.p;
amplitude = spec.inputs(1, 1);
bias = spec.inputs(1, 2);
frequency = spec.inputs(1, 3);
phase = spec.inputs(1, 4);
source_temperature = @(time) amplitude * sin(2 * pi * frequency * time + phase) + bias;
u_in = energy_from_superheating(fluid, p.SH0, p.p0);
u_out = energy_from_enthalpy(fluid, p.h_out, fluid.p_atm);
u_C = energy_from_void_fraction(fluid, p.alpha_C, p.p_C);
u_c0 = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.Tc0, p.pc0), p.pc0);
rho_c0 = 1 / specific_volume(fluid, u_c0, p.pc0);
x0 = [p.pc0; u_c0; rho_c0];
S = p.area_port;
reservoir_ht = @(u, pressure, mdot) u + pressure * specific_volume(fluid, u, pressure) + (specific_volume(fluid, u, pressure) * mdot / S)^2 / 2;
% 대수 미지수 z = [u0 u1 ṁ_R ht_R u2 ṁ_B ht_B u3 u5 ṁ_C ht_C u6] (u3 = u4: 유량 센서 양쪽 절점).
scale = [1e6; 1e6; 1e-2; 1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e-2; 1e6; 1e6];
z = [u_in; u_c0; 1e-2; u_in; u_c0; 1e-2; u_c0; u_c0; u_c0; 1e-3; u_c0; u_c0];
J = [];
    function [r, out] = algebraic(x, z)
        p_I = x(1);
        u_I = x(2);
        mass = x(3) * p.V;
        u0 = z(1);
        u1 = z(2);
        mdot_R = z(3);
        ht_R = z(4);
        u2 = z(5);
        mdot_B = z(6);
        ht_B = z(7);
        u3 = z(8);
        u5 = z(9);
        mdot_C = z(10);
        ht_C = z(11);
        u6 = z(12);
        % 입구 저장조 n0 → 고정 조임 → 체적실 A.
        Phi_res_in = convection(fluid, -mdot_R, p.p0, u0, reservoir_ht(u_in, p.p0, -mdot_R), S);
        Phi_RA = convection(fluid, mdot_R, p.p0, u0, ht_R, S);
        Phi_RB = convection(fluid, -mdot_R, p_I, u1, ht_R, S);
        Phi_CA = convection(fluid, mdot_R, p_I, u1, chamber_total_enthalpy(p_I, u_I, mass, p.V, mdot_R, S), S);
        % 체적실 B → 저항 B (v_nom) → 유량 센서 → 대기 저장조.
        Phi_CB = convection(fluid, -mdot_B, p_I, u2, chamber_total_enthalpy(p_I, u_I, mass, p.V, -mdot_B, S), S);
        Phi_BA = convection(fluid, mdot_B, p_I, u2, ht_B, S);
        Phi_BB = convection(fluid, -mdot_B, fluid.p_atm, u3, ht_B, S);
        Phi_res_out = convection(fluid, mdot_B, fluid.p_atm, u3, reservoir_ht(u_out, fluid.p_atm, mdot_B), S);
        % 체적실 C → 저항 C → 저장조 (1.5e5 Pa, 기공률 0.95). 흐름이 뒤집힐 수 있다.
        Phi_CC = convection(fluid, -mdot_C, p_I, u5, chamber_total_enthalpy(p_I, u_I, mass, p.V, -mdot_C, S), S);
        Phi_KA = convection(fluid, mdot_C, p_I, u5, ht_C, S);
        Phi_KB = convection(fluid, -mdot_C, p.p_C, u6, ht_C, S);
        Phi_res_C = convection(fluid, mdot_C, p.p_C, u6, reservoir_ht(u_C, p.p_C, mdot_C), S);
        r = [Phi_res_in + Phi_RA
            restriction_residual(fluid, mdot_R, p.p0, u0, p_I, u1, p.S_R, S) / 1e5
            Phi_RA + Phi_RB
            Phi_RB + Phi_CA
            Phi_CB + Phi_BA
            resistance_residual(fluid, mdot_B, p_I, u2, fluid.p_atm, u3, p.dp_B, p.mdot_B, p.v_B) / 1e5
            Phi_BA + Phi_BB
            Phi_BB + Phi_res_out
            Phi_CC + Phi_KA
            resistance_residual(fluid, mdot_C, p_I, u5, p.p_C, u6, p.dp_C, p.mdot_C, 0) / 1e5
            Phi_KA + Phi_KB
            Phi_KB + Phi_res_C];
        out = struct('Phi_C', Phi_CA + Phi_CB + Phi_CC, 'mdot_C', mdot_R - mdot_B - mdot_C, 'Phi_B', -Phi_BB, 'mdot_B', mdot_B);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(x, w), z, scale, J);
        [~, out] = algebraic(x, z);
        T_I = temperature(fluid, x(2), x(1));
        Q = (source_temperature(time) - T_I) / p.R_th;
        [dp_dt, du_dt, dm_dt] = chamber_rates(fluid, x(1), x(2), x(3), p.V, p.tau, out.mdot_C, out.Phi_C + Q);
        dx = [dp_dt; du_dt; dm_dt / p.V];
    end
    function row = outputs(x)
        [z, J] = newton(@(w) algebraic(x, w), z, scale, J);
        [~, out] = algebraic(x, z);
        p_I = x(1);
        v3 = specific_volume(fluid, z(8), fluid.p_atm);
        T2 = temperature(fluid, z(5), p_I);
        row = [out.mdot_B, out.mdot_B * v3, out.Phi_B, p_I, T2, z(5), p_I - fluid.p_atm];
    end
[z, J] = newton(@(w) algebraic(x0, w), z, scale, J);
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1]);
[t, x] = ode89(@rates, t, x0, options);
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(x(k, :)');
end
end

%% TP4 (059g3)

function [t, y] = solve_tp4(spec, fluid, rel_tol)
p = spec.p;
signal = @(k, time) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * time + spec.inputs(k, 4)) + spec.inputs(k, 2);
u_in = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.T0, p.p0), p.p0);
u_out = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.T_out, fluid.p_atm), fluid.p_atm);
u_c0 = energy_from_unorm(fluid, p.xc0, p.pc0);
rho_c0 = 1 / specific_volume(fluid, u_c0, p.pc0);
x0 = [p.pc0; u_c0; rho_c0];
S = p.area_port;
S_pB = p.area_pump_B;
reservoir_ht = @(u, pressure, mdot) u + pressure * specific_volume(fluid, u, pressure) + (specific_volume(fluid, u, pressure) * mdot / S)^2 / 2;
% 대수 미지수 z = [u0 u1 ṁ_P ht_P w_P(4) ht_R u2 u3 ṁ_F ht_F w_F(4) u4] (u4 = u5: 유량 센서 양쪽 절점).
% w = [u_outA u_outB u_inA u_inB] (원천의 등엔트로피 내부 미지수).
scale = [1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6];
% 시작 추정: 펌프 쪽은 입구 액체, 유량 원천 쪽은 체적실 상태.
z = [u_in; u_in; 5e-3; u_in; u_in; u_in; u_in; u_in; u_in; u_in; u_c0; 5e-3; u_c0; u_c0; u_c0; u_c0; u_c0; u_c0];
J = [];
    function [r, out] = algebraic(time, x, z)
        p_I = x(1);
        u_I = x(2);
        mass = x(3) * p.V;
        p1 = p.p0 + signal(1, time);
        volumetric_flow = signal(3, time);
        u0 = z(1);
        u1 = z(2);
        mdot_P = z(3);
        ht_P = z(4);
        w_P = z(5:8);
        ht_R = z(9);
        u2 = z(10);
        u3 = z(11);
        mdot_F = z(12);
        ht_F = z(13);
        w_F = z(14:17);
        u4 = z(18);
        % 저장조 n0 → 압력 원천 (A S, B S_pB) → n1.
        Phi_res_in = convection(fluid, -mdot_P, p.p0, u0, reservoir_ht(u_in, p.p0, -mdot_P), S);
        Phi_PA = convection(fluid, mdot_P, p.p0, u0, ht_P, S);
        Phi_PB = convection(fluid, -mdot_P, p1, u1, ht_P, S_pB);
        [isentropic_P, power_P] = isentropic_source(fluid, p.p0, p1, mdot_P, ht_P, w_P, S, S_pB);
        % n1 → 유동 저항 (K₂) → n2 → 체적실 A.
        Phi_RA = convection(fluid, mdot_P, p1, u1, ht_R, S);
        Phi_RB = convection(fluid, -mdot_P, p_I, u2, ht_R, S);
        Phi_CA = convection(fluid, mdot_P, p_I, u2, chamber_total_enthalpy(p_I, u_I, mass, p.V, mdot_P, S), S);
        % 체적실 B → n3 → 부피 유량 원천 (등엔트로피) → n4 → 유량 센서 → 대기 저장조.
        Phi_CB = convection(fluid, -mdot_F, p_I, u3, chamber_total_enthalpy(p_I, u_I, mass, p.V, -mdot_F, S), S);
        Phi_FA = convection(fluid, mdot_F, p_I, u3, ht_F, S);
        Phi_FB = convection(fluid, -mdot_F, fluid.p_atm, u4, ht_F, S);
        [isentropic_F, power_F] = isentropic_source(fluid, p_I, fluid.p_atm, mdot_F, ht_F, w_F, S, S);
        if volumetric_flow >= 0
            v_out = specific_volume(fluid, w_F(2), fluid.p_atm);
        else
            v_out = specific_volume(fluid, w_F(1), p_I);
        end
        Phi_res_out = convection(fluid, mdot_F, fluid.p_atm, u4, reservoir_ht(u_out, fluid.p_atm, mdot_F), S);
        r = [Phi_res_in + Phi_PA
            Phi_PA + Phi_PB + power_P
            isentropic_P
            Phi_PB + Phi_RA
            resistance_residual(fluid, mdot_P, p1, u1, p_I, u2, p.dp, p.mdot, 0) / 1e5
            Phi_RA + Phi_RB
            Phi_RB + Phi_CA
            Phi_CB + Phi_FA
            (mdot_F - volumetric_flow / v_out) * 1e2
            Phi_FA + Phi_FB + power_F
            isentropic_F
            Phi_FB + Phi_res_out];
        out = struct('Phi_C', Phi_CA + Phi_CB, 'mdot_C', mdot_P - mdot_F, 'Phi_sensor', -Phi_FB, 'mdot_F', mdot_F, 'p1', p1);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        T_I = temperature(fluid, x(2), x(1));
        Q = (signal(2, time) - T_I) / p.R_th;
        [dp_dt, du_dt, dm_dt] = chamber_rates(fluid, x(1), x(2), x(3), p.V, p.tau, out.mdot_C, out.Phi_C + Q);
        dx = [dp_dt; du_dt; dm_dt / p.V];
    end
    function row = outputs(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        p_I = x(1);
        row = [out.mdot_F, out.Phi_sensor, p_I, temperature(fluid, z(11), p_I), z(11), ...
            out.p1, temperature(fluid, z(2), out.p1), z(2)];
    end
[z, J] = newton(@(w) algebraic(0, x0, w), z, scale, J);
z_start = z;
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1]);
[t, x] = ode89(@rates, t, x0, options);
% 출력은 시간 순서로 다시 푼다. 적분 끝의 z에서 t = 0으로 건너뛰면 뉴턴이 발산할 수 있어 시작 해로 되돌린다.
z = z_start;
J = [];
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(t(k), x(k, :)');
end
end

%% TP5 (059g3)

function [t, y] = solve_tp5(spec, fluid, rel_tol)
p = spec.p;
signal = @(k, time) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * time + spec.inputs(k, 4)) + spec.inputs(k, 2);
u_in = energy_from_superheating(fluid, p.SH0, p.p0);
u_out = energy_from_unorm(fluid, p.x_out, p.p_out);
u_liq = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.T_liq, p.p_liq), p.p_liq);
u_c0 = energy_from_unorm(fluid, unorm_from_temperature(fluid, p.Tc0, p.pc0), p.pc0);
rho_c0 = 1 / specific_volume(fluid, u_c0, p.pc0);
x0 = [p.pc0; u_c0; rho_c0];
S = p.area_port;
S_fB = p.area_source_B;
p1 = p.p0 + p.dp_source;
reservoir_ht = @(u, pressure, mdot) u + pressure * specific_volume(fluid, u, pressure) + (specific_volume(fluid, u, pressure) * mdot / S)^2 / 2;
% 대수 미지수 z = [u0 u1 ṁ_P ht_P ht_R u2 u3 ht_F w_F(4) u4 ṁ_V ht_V uo_VA uo_VB u5 u6].
% 질량 유량 원천의 ṁ_F는 입력이다. 부피 유량 원천 (A n5, B n6)은 일률 없음이고 나가는 상태 uo_VA, uo_VB를 가진다.
scale = [1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e6; 1e6];
z = [u_in; u_in; 3e-3; u_in; u_in; u_c0; u_c0; u_c0; u_c0; u_out; u_c0; u_out; u_out; -1e-3; u_c0; u_c0; u_c0; u_c0; u_c0];
J = [];
    function [r, out] = algebraic(time, x, z)
        p_I = x(1);
        u_I = x(2);
        mass = x(3) * p.V;
        mdot_F = signal(2, time);
        u0 = z(1);
        u1 = z(2);
        mdot_P = z(3);
        ht_P = z(4);
        ht_R = z(5);
        u2 = z(6);
        u3 = z(7);
        ht_F = z(8);
        w_F = z(9:12);
        u4 = z(13);
        mdot_V = z(14);
        ht_V = z(15);
        outlet_A = z(16);
        outlet_B = z(17);
        u5 = z(18);
        u6 = z(19);
        % 증기 저장조 n0 → 압력 원천 (상수, 일률 없음) → n1 → 유동 저항 → n2 → 체적실 A.
        Phi_res_in = convection(fluid, -mdot_P, p.p0, u0, reservoir_ht(u_in, p.p0, -mdot_P), S);
        Phi_PA = convection(fluid, mdot_P, p.p0, u0, ht_P, S);
        Phi_PB = convection(fluid, -mdot_P, p1, u1, ht_P, S);
        Phi_RA = convection(fluid, mdot_P, p1, u1, ht_R, S);
        Phi_RB = convection(fluid, -mdot_P, p_I, u2, ht_R, S);
        Phi_CA = convection(fluid, mdot_P, p_I, u2, chamber_total_enthalpy(p_I, u_I, mass, p.V, mdot_P, S), S);
        % 체적실 B → n3 → 질량 유량 원천 (입력, 등엔트로피, A S, B S_fB) → n4 → 유량 센서 → 혼합물 저장조.
        Phi_CB = convection(fluid, -mdot_F, p_I, u3, chamber_total_enthalpy(p_I, u_I, mass, p.V, -mdot_F, S), S);
        Phi_FA = convection(fluid, mdot_F, p_I, u3, ht_F, S);
        Phi_FB = convection(fluid, -mdot_F, p.p_out, u4, ht_F, S_fB);
        [isentropic_F, power_F] = isentropic_source(fluid, p_I, p.p_out, mdot_F, ht_F, w_F, S, S_fB);
        Phi_res_out = convection(fluid, mdot_F, p.p_out, u4, reservoir_ht(u_out, p.p_out, mdot_F), S);
        % 체적실 C → n6 → 부피 유량 원천 (B n6, A n5, V < 0) → n5 → 저장조. ṁ_V는 A로 들어가는 유량이다.
        Phi_CC = convection(fluid, mdot_V, p_I, u6, chamber_total_enthalpy(p_I, u_I, mass, p.V, mdot_V, S), S);
        Phi_VB = convection(fluid, -mdot_V, p_I, u6, ht_V, S);
        Phi_VA = convection(fluid, mdot_V, p.p_liq, u5, ht_V, S);
        Phi_res_liq = convection(fluid, -mdot_V, p.p_liq, u5, reservoir_ht(u_liq, p.p_liq, -mdot_V), S);
        if p.V_vent >= 0
            v_out = specific_volume(fluid, outlet_B, p_I);
        else
            v_out = specific_volume(fluid, outlet_A, p.p_liq);
        end
        r = [Phi_res_in + Phi_PA
            Phi_PA + Phi_PB
            Phi_PB + Phi_RA
            resistance_residual(fluid, mdot_P, p1, u1, p_I, u2, p.dp_R, p.mdot_R, 0) / 1e5
            Phi_RA + Phi_RB
            Phi_RB + Phi_CA
            Phi_CB + Phi_FA
            Phi_FA + Phi_FB + power_F
            isentropic_F
            Phi_FB + Phi_res_out
            (mdot_V - p.V_vent / v_out) * 1e2
            Phi_VA + Phi_VB
            total_enthalpy(fluid, outlet_A, p.p_liq, mdot_V, S) - ht_V
            total_enthalpy(fluid, outlet_B, p_I, mdot_V, S) - ht_V
            Phi_VA + Phi_res_liq
            Phi_VB + Phi_CC];
        out = struct('Phi_C', Phi_CA + Phi_CB + Phi_CC, 'mdot_C', mdot_P - mdot_F + mdot_V, 'Phi_sensor', -Phi_FB, 'mdot_F', mdot_F);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        T_I = temperature(fluid, x(2), x(1));
        Q = (signal(1, time) - T_I) / p.R_th;
        [dp_dt, du_dt, dm_dt] = chamber_rates(fluid, x(1), x(2), x(3), p.V, p.tau, out.mdot_C, out.Phi_C + Q);
        dx = [dp_dt; du_dt; dm_dt / p.V];
    end
    function row = outputs(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        p_I = x(1);
        row = [out.mdot_F, out.Phi_sensor, p_I, temperature(fluid, z(7), p_I), z(7), ...
            p_I, temperature(fluid, z(19), p_I), z(19)];
    end
[z, J] = newton(@(w) algebraic(0, x0, w), z, scale, J);
z_start = z;
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1]);
[t, x] = ode89(@rates, t, x0, options);
% 출력은 시간 순서로 다시 푼다. 적분 끝의 z에서 t = 0으로 건너뛰면 뉴턴이 발산할 수 있어 시작 해로 되돌린다.
z = z_start;
J = [];
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(t(k), x(k, :)');
end
end

%% 관 (059h)

function pipe = pipe_geometry(len, area, Dh, tau)
% 관의 고정 값: 길이, 면적, 수력 직경, 체적, 벽 면적, 유효 길이 (L + 0.1 m), 거칠기 항 (15e-6 m), 상수 (Simscape 기본값).
pipe.L = len;
pipe.S = area;
pipe.D = Dh;
pipe.V = area * len;
pipe.S_H = 4 * area / Dh * len;
pipe.L_eff = len + 0.1;
pipe.rough = (15e-6 / Dh / 3.7)^1.11;
pipe.Re_lam = 2000;
pipe.Re_tur = 4000;
pipe.f_s = 64;
pipe.Nu_lam = 3.66;
pipe.tau = tau;
end

function f = haaland(Re, rough)
f = 1 / (-1.8 * log10(6.9 / Re + rough))^2;
end

function [momentum, energy_residual] = pipe_port(fluid, pipe, p_I, u_I, mass, mdot, p_X, u_X)
% 관 포트 하나. momentum: |δv| ṁ/S + Δp_f (= p_X − p_I − 관성 압력).
% energy_residual: u_X + p_X v_X − u_I − p_I V/m − (V/m − v_X) |V/m + v_X| (ṁ/S)²/2.
v_mass = pipe.V / mass;
unorm_I = normalized_energy(fluid, u_I, p_I);
mu = fluid.nu(unorm_I, p_I) / fluid.v(unorm_I, p_I);
v_X = specific_volume(fluid, u_X, p_X);
Re = abs(mdot) * pipe.D / (pipe.S * mu);
f = haaland(max(Re, 1), pipe.rough);
loss_lam = mdot * v_mass * mu * pipe.f_s * pipe.L_eff / (4 * pipe.D^2 * pipe.S);
loss_tur = mdot * abs(mdot) * v_mass * f * pipe.L_eff / (4 * pipe.D * pipe.S^2);
loss = blend(loss_lam, loss_tur, pipe.Re_lam, pipe.Re_tur, Re);
delta_velocity = (v_mass - v_X) * mdot / pipe.S;
momentum = abs(delta_velocity) * mdot / pipe.S + loss;
energy_residual = u_X + p_X * v_X - u_I - p_I * v_mass - (v_mass - v_X) * abs(v_mass + v_X) * (mdot / pipe.S)^2 / 2;
end

function ht = pipe_total_enthalpy(pipe, p_I, u_I, mass, mdot)
% 관 포트의 나가는 흐름 총엔탈피: u + p V/m + (ṁ L/m)²/2.
ht = u_I + p_I * pipe.V / mass + (mdot * pipe.L / mass)^2 / 2;
end

function h = pipe_heat_coefficient(fluid, pipe, p_I, u_I, mdot_A, mdot_B)
% 벽 열전달 계수 [W/(m²·K)]: 단상 Gnielinski와 2상 상관식을 기공률과 ũ로 잇는다.
unorm = normalized_energy(fluid, u_I, p_I);
v_I = fluid.v(unorm, p_I);
mu = fluid.nu(unorm, p_I) / v_I;
k_I = fluid.k(unorm, p_I);
Pr = fluid.Pr(unorm, p_I);
v_l = fluid.v(0, p_I);
v_v = fluid.v(1, p_I);
mu_l = fluid.nu(0, p_I) / v_l;
k_l = fluid.k(0, p_I);
Pr_l = fluid.Pr(0, p_I);
mdot_avg = abs(mdot_A - mdot_B) / 2;
Re = mdot_avg * pipe.D / (pipe.S * mu);
Re1 = max(Re, 1000);
f = haaland(Re1, pipe.rough);
denominator = max(1 + 12.7 * sqrt(f / 8) * (Pr^(2 / 3) - 1), 1e-6);
Nu = max(f / 8 * (Re1 - 1000) * Pr / denominator, pipe.Nu_lam);
Re_l = mdot_avg * pipe.D / (pipe.S * mu_l);
ratio = sqrt(v_v / v_l);
if unorm < 0
    weight = 1;
elseif unorm > 1
    weight = ratio;
else
    weight = 1 - unorm + unorm * ratio;
end
Nu_mix = max(0.05 * (weight * Re_l)^0.8 * Pr_l^0.33, pipe.Nu_lam);
if unorm <= 0 || unorm >= 1
    alpha = unorm;
else
    alpha = v_v * unorm / (v_l + (v_v - v_l) * unorm);
end
range = fluid.transition_range;
h = blend(blend(Nu * k_I / pipe.D, Nu_mix * k_l / pipe.D, 0, range, alpha), Nu * k_I / pipe.D, 1 - range, 1, unorm);
end

%% TP6 (059h)

function [t, y] = solve_tp6(spec, fluid, rel_tol)
p = spec.p;
signal = @(k, time) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * time + spec.inputs(k, 4)) + spec.inputs(k, 2);
S = p.area_port;
pipe1 = pipe_geometry(p.L1, S, p.Dh, 0.1);
pipe2 = pipe_geometry(p.L2, S, p.Dh, 0.1);
u_in = energy_from_unorm(fluid, p.x0, p.p0);
u_out = energy_from_unorm(fluid, p.x_out, p.p_out);
u_init = energy_from_unorm(fluid, p.x_init, p.p_init);
rho_init = 1 / specific_volume(fluid, u_init, p.p_init);
% 상태 x = [p_1 u_1 ρ_1 p_2 u_2 ρ_2 ṁ_2A ṁ_2B] (관 1, 관 2, 관 2의 포트 유량).
x0 = [p.p_init; u_init; rho_init; p.p_init; u_init; rho_init; 0; 0];
reservoir_ht = @(u, pressure, mdot) u + pressure * specific_volume(fluid, u, pressure) + (specific_volume(fluid, u, pressure) * mdot / S)^2 / 2;
% 대수 미지수 z = [u0 u1 ṁ_S ht_S u_1A u_1B p3 u3 u_2A u_2B u4].
% 원천 (일률 없음)의 두 포트는 ht_S를 같이 쓴다. 유량 센서 양쪽 절점은 같은 (p, u)다. ṁ_1A = ṁ_S, ṁ_1B = −ṁ_2A.
scale = [1e6; 1e6; 1e-2; 1e6; 1e6; 1e6; 1e5; 1e6; 1e6; 1e6; 1e6];
z = [u_in; u_init; 0; u_init; u_init; u_init; p.p_init; u_init; u_init; u_init; u_out];
J = [];
    function [r, out] = algebraic(time, x, z)
        p1 = p.p0 + signal(1, time);
        mass1 = x(3) * pipe1.V;
        mass2 = x(6) * pipe2.V;
        mdot_2A = x(7);
        mdot_2B = x(8);
        u0 = z(1);
        u1 = z(2);
        mdot_S = z(3);
        ht_S = z(4);
        u_1A = z(5);
        u_1B = z(6);
        p3 = z(7);
        u3 = z(8);
        u_2A = z(9);
        u_2B = z(10);
        u4 = z(11);
        mdot_1B = -mdot_2A;
        Phi_res_in = convection(fluid, -mdot_S, p.p0, u0, reservoir_ht(u_in, p.p0, -mdot_S), S);
        Phi_SA = convection(fluid, mdot_S, p.p0, u0, ht_S, S);
        Phi_SB = convection(fluid, -mdot_S, p1, u1, ht_S, S);
        Phi_1A = convection(fluid, mdot_S, p1, u1, pipe_total_enthalpy(pipe1, x(1), x(2), mass1, mdot_S), S);
        Phi_1B = convection(fluid, mdot_1B, p3, u3, pipe_total_enthalpy(pipe1, x(1), x(2), mass1, mdot_1B), S);
        Phi_2A = convection(fluid, mdot_2A, p3, u3, pipe_total_enthalpy(pipe2, x(4), x(5), mass2, mdot_2A), S);
        Phi_2B = convection(fluid, mdot_2B, p.p_out, u4, pipe_total_enthalpy(pipe2, x(4), x(5), mass2, mdot_2B), S);
        Phi_res_out = convection(fluid, -mdot_2B, p.p_out, u4, reservoir_ht(u_out, p.p_out, -mdot_2B), S);
        [momentum_1A, energy_1A] = pipe_port(fluid, pipe1, x(1), x(2), mass1, mdot_S, p1, u_1A);
        [momentum_1B, energy_1B] = pipe_port(fluid, pipe1, x(1), x(2), mass1, mdot_1B, p3, u_1B);
        [momentum_2A, energy_2A] = pipe_port(fluid, pipe2, x(4), x(5), mass2, mdot_2A, p3, u_2A);
        [momentum_2B, energy_2B] = pipe_port(fluid, pipe2, x(4), x(5), mass2, mdot_2B, p.p_out, u_2B);
        r = [Phi_res_in + Phi_SA
            Phi_SA + Phi_SB
            Phi_SB + Phi_1A
            (p1 - x(1) - momentum_1A) / 1e5
            energy_1A
            (p3 - x(1) - momentum_1B) / 1e5
            energy_1B
            Phi_1B + Phi_2A
            energy_2A
            energy_2B
            Phi_2B + Phi_res_out];
        out = struct('Phi_1', Phi_1A + Phi_1B, 'mdot_1', mdot_S + mdot_1B, 'Phi_2', Phi_2A + Phi_2B, ...
            'inertia_A', p3 - x(4) - momentum_2A, 'inertia_B', p.p_out - x(4) - momentum_2B, 'p1', p1);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        % 관 1 벽: 온도 원천 → 열 저항 → 벽 (h A) → 유체. 직렬 저항으로 Q를 닫힌 꼴로 푼다.
        T_1 = temperature(fluid, x(2), x(1));
        hA = pipe_heat_coefficient(fluid, pipe1, x(1), x(2), z(3), -x(7)) * pipe1.S_H;
        Q = (signal(2, time) - T_1) / (p.R_th + 1 / hA);
        [dp1, du1, dm1] = chamber_rates(fluid, x(1), x(2), x(3), pipe1.V, pipe1.tau, out.mdot_1, out.Phi_1 + Q);
        [dp2, du2, dm2] = chamber_rates(fluid, x(4), x(5), x(6), pipe2.V, pipe2.tau, x(7) + x(8), out.Phi_2);
        inertance = pipe2.L / (2 * pipe2.S);
        dx = [dp1; du1; dm1 / pipe1.V; dp2; du2; dm2 / pipe2.V; out.inertia_A / inertance; out.inertia_B / inertance];
    end
    function row = outputs(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        p3 = z(7);
        row = [z(3), -convection(fluid, -z(3), out.p1, z(2), z(4), S), p3, temperature(fluid, z(8), p3), z(8), ...
            out.p1, temperature(fluid, z(2), out.p1), z(2)];
    end
[z, J] = newton(@(w) algebraic(0, x0, w), z, scale, J);
z_start = z;
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1; 1e5; 1e6; 1; 1e-2; 1e-2]);
[t, x] = ode89(@rates, t, x0, options);
z = z_start;
J = [];
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(t(k), x(k, :)');
end
end

%% TP7 (059h)

function [dp_dt, du_dt, drho_dt] = converter_rates(fluid, p_I, u_I, mass, volume, volume_rate, volume_init, tau, mdot, Phi_sum)
% 변환기 상태 미분 (Simscape 식): m u̇ = ΣΦ − p dV/dt − ṁ u,
% (∂ρ/∂p ṗ + ∂ρ/∂u u̇) V + (dV/dt)/v = ṁ + (m − V/v)/τ, dρ_c/dt = ṁ/V_init.
unorm = normalized_energy(fluid, u_I, p_I);
range = fluid.transition_range;
dp_rho = blend(blend(fluid.dp_liq(unorm, p_I), fluid.dp_mix(unorm, p_I), 0, range, unorm), fluid.dp_vap(unorm, p_I), 1 - range, 1, unorm);
du_rho = blend(blend(fluid.du_liq(unorm, p_I), fluid.du_mix(unorm, p_I), 0, range, unorm), fluid.du_vap(unorm, p_I), 1 - range, 1, unorm);
v_I = fluid.v(unorm, p_I);
correction = (mass - volume / v_I) / tau;
du_dt = (Phi_sum - p_I * volume_rate - mdot * u_I) / mass;
dp_dt = ((mdot + correction - volume_rate / v_I) / volume - du_rho * du_dt) / dp_rho;
drho_dt = mdot / volume_init;
end

function [t, y] = solve_tp7(spec, fluid, rel_tol)
p = spec.p;
signal = @(k, time) spec.inputs(k, 1) * sin(2 * pi * spec.inputs(k, 3) * time + spec.inputs(k, 4)) + spec.inputs(k, 2);
S = p.area_port;
tau = 0.1;
u_in = energy_from_unorm(fluid, p.x0, p.p0);
u_vent = energy_from_unorm(fluid, p.x_vent, p.p_vent);
% 병진 변환기: V = V1 + S x (양 방향), V_init = V1 + S x₀. 회전 변환기: V = V2 − D θ (음 방향), θ = 입력,
% V_init = V2 (각도 입력이면 Simscape의 θ_init은 0), ρ_c(0) = V(0)/v₀/V_init.
u_t0 = energy_from_unorm(fluid, p.x10, p.p10);
u_r0 = energy_from_unorm(fluid, p.x20, p.p20);
volume_t_init = p.V1 + p.S * p.xd0;
volume_r_init = p.V2;
volume_r0 = p.V2 - p.D * signal(2, 0);
rho_t0 = 1 / specific_volume(fluid, u_t0, p.p10);
rho_r0 = volume_r0 / specific_volume(fluid, u_r0, p.p20) / volume_r_init;
% 상태 x = [p_t u_t ρ_t x_c v T_m p_r u_r ρ_r ω] (x_c는 변환기 변위, v는 질량 속도, T_m은 열 질량 온도, ω는 축 속도).
x0 = [p.p10; u_t0; rho_t0; p.xd0; 0; p.Tm0; p.p20; u_r0; rho_r0; 0];
reservoir_ht = @(u, pressure, mdot) u + pressure * specific_volume(fluid, u, pressure) + (specific_volume(fluid, u, pressure) * mdot / S)^2 / 2;
converter_ht = @(p_I, u_I, mass, volume, mdot) u_I + p_I * volume / mass + (mdot * volume / mass / S)^2 / 2;
% 대수 미지수 z = [u0 u1 ṁ_S ht_S ht_R1 u2 ṁ_R2 ht_R2 u3 ṁ_V ht_V u6]. 유량 센서 양쪽 절점은 같은 (p, u)이고 ṁ_R1 = ṁ_S다.
% 회전 변환기로 들어가는 유량은 ṁ_R2 − ṁ_V다 (ṁ_V: n3에서 배출 저장조로).
scale = [1e6; 1e6; 1e-3; 1e6; 1e6; 1e6; 1e-3; 1e6; 1e6; 1e-3; 1e6; 1e6];
z = [u_in; u_in; 2e-3; u_in; u_in; u_t0; 2e-3; u_t0; u_r0; 2e-3; u_r0; u_vent];
J = [];
    function [r, out] = algebraic(time, x, z)
        p1 = p.p0 + signal(1, time);
        p_t = x(1);
        p_r = x(7);
        mass_t = x(3) * volume_t_init;
        mass_r = x(9) * volume_r_init;
        volume_t = p.V1 + p.S * x(4);
        volume_r = p.V2 - p.D * signal(2, time);
        u0 = z(1);
        u1 = z(2);
        mdot_S = z(3);
        ht_S = z(4);
        ht_R1 = z(5);
        u2 = z(6);
        mdot_R2 = z(7);
        ht_R2 = z(8);
        u3 = z(9);
        mdot_V = z(10);
        ht_V = z(11);
        u6 = z(12);
        mdot_T = mdot_S - mdot_R2;
        mdot_Rot = mdot_R2 - mdot_V;
        Phi_res_in = convection(fluid, -mdot_S, p.p0, u0, reservoir_ht(u_in, p.p0, -mdot_S), S);
        Phi_SA = convection(fluid, mdot_S, p.p0, u0, ht_S, S);
        Phi_SB = convection(fluid, -mdot_S, p1, u1, ht_S, S);
        Phi_R1A = convection(fluid, mdot_S, p1, u1, ht_R1, S);
        Phi_R1B = convection(fluid, -mdot_S, p_t, u2, ht_R1, S);
        Phi_T = convection(fluid, mdot_T, p_t, u2, converter_ht(p_t, x(2), mass_t, volume_t, mdot_T), S);
        Phi_R2A = convection(fluid, mdot_R2, p_t, u2, ht_R2, S);
        Phi_R2B = convection(fluid, -mdot_R2, p_r, u3, ht_R2, S);
        Phi_Rot = convection(fluid, mdot_Rot, p_r, u3, converter_ht(p_r, x(8), mass_r, volume_r, mdot_Rot), S);
        Phi_VA = convection(fluid, mdot_V, p_r, u3, ht_V, S);
        Phi_VB = convection(fluid, -mdot_V, p.p_vent, u6, ht_V, S);
        Phi_res_vent = convection(fluid, mdot_V, p.p_vent, u6, reservoir_ht(u_vent, p.p_vent, mdot_V), S);
        r = [Phi_res_in + Phi_SA
            Phi_SA + Phi_SB
            Phi_SB + Phi_R1A
            resistance_residual(fluid, mdot_S, p1, u1, p_t, u2, p.dp_r, p.mdot_r, 0) / 1e4
            Phi_R1A + Phi_R1B
            Phi_R1B + Phi_T + Phi_R2A
            resistance_residual(fluid, mdot_R2, p_t, u2, p_r, u3, p.dp_r, p.mdot_r, 0) / 1e4
            Phi_R2A + Phi_R2B
            Phi_R2B + Phi_Rot + Phi_VA
            resistance_residual(fluid, mdot_V, p_r, u3, p.p_vent, u6, p.dp_r, p.mdot_r, 0) / 1e4
            Phi_VA + Phi_VB
            Phi_VB + Phi_res_vent];
        out = struct('mdot_Rot', mdot_Rot, 'mdot_T', mdot_T, 'Phi_T', Phi_T, 'Phi_Rot', Phi_Rot, 'mass_t', mass_t, 'mass_r', mass_r, ...
            'volume_t', volume_t, 'volume_r', volume_r, 'p1', p1);
    end
    function dx = rates(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        % 병진 변환기와 열 질량.
        T_t = temperature(fluid, x(2), x(1));
        Q_t = (x(6) - T_t) / p.R_th;
        volume_rate_t = p.S * x(5);
        [dp_t, du_t, drho_t] = converter_rates(fluid, x(1), x(2), out.mass_t, out.volume_t, volume_rate_t, volume_t_init, tau, out.mdot_T, out.Phi_T + Q_t);
        % 질량: m dv/dt = S (p_I − p_atm) − k (x_c − x₀) − c v (스프링은 시작 변위에서 늘어남 0).
        force = p.S * (x(1) - fluid.p_atm) - p.k * (x(4) - p.xd0) - p.c * x(5);
        % 회전 변환기 (음 방향): dV/dt = −D ω, R의 토크 −D (p_I − p_env).
        volume_rate_r = -p.D * x(10);
        [dp_r, du_r, drho_r] = converter_rates(fluid, x(7), x(8), out.mass_r, out.volume_r, volume_rate_r, volume_r_init, tau, out.mdot_Rot, out.Phi_Rot);
        torque = -p.D * (x(7) - p.p_env) - p.cr * x(10);
        dx = [dp_t; du_t; drho_t; x(5); force / p.m; -Q_t / (p.m_th * p.c_th); dp_r; du_r; drho_r; torque / p.J];
    end
    function row = outputs(time, x)
        [z, J] = newton(@(w) algebraic(time, x, w), z, scale, J);
        [~, out] = algebraic(time, x, z);
        row = [z(3), -convection(fluid, -z(3), out.p1, z(2), z(4), S), x(1), temperature(fluid, z(6), x(1)), z(6), ...
            x(7), temperature(fluid, z(9), x(7)), z(9)];
    end
[z, J] = newton(@(w) algebraic(0, x0, w), z, scale, J);
z_start = z;
t = linspace(0, spec.t_end, spec.n_out)';
options = odeset('RelTol', rel_tol, 'AbsTol', rel_tol * [1e5; 1e6; 1; 1e-2; 1e-2; 1e2; 1e5; 1e6; 1; 1e-2]);
[t, x] = ode89(@rates, t, x0, options);
z = z_start;
J = [];
y = zeros(numel(t), numel(spec.output_names));
for k = 1:numel(t)
    y(k, :) = outputs(t(k), x(k, :)');
end
end
