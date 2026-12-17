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
% - 대수 미지수 (절점 u, 흐름 ṁ, 공유 ht_I)는 매 상태 미분 계산에서 뉴턴 (유한 차분 야코비안)으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2 || isempty(names)
    names = {'TP1', 'TP2', 'TP3'};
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
