# Simscape Fluids 3-Zone Pipe (2P): 액체·혼합·증기 세 영역으로 나눈 2상 관 (이동 경계 모델).
# 원본은 .sscp라 식은 공개 문서의 뼈대와 PC Simscape 탐침에서 찾았다 (docs/reports/501n-three-zone-pipe-2p-probe.md).

const THREE_ZONE_PIPE_PORTS = (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy, Thermal)
const THREE_ZONE_PIPE_SUFFIXES = ("", TWO_PHASE_ENERGY_SUFFIX, "", TWO_PHASE_ENERGY_SUFFIX, "")
# 단상 영역 NTU의 상한 (영역 길이 식에서만 자른다).
const THREE_ZONE_MAXIMUM_NTU = 15.0
# 유량, 총괄 열전달 계수, 영역 길이의 거름 시간 상수 [s], 압력 식 되돌림 시간 상수 [s].
const THREE_ZONE_FILTER_TIME_S = 1.0
# 입구 상태 식의 질량 비 (0.2 M du_in/dt = Σ max(ṁ, 0)(u_X − u_in)).
const THREE_ZONE_INLET_MASS_RATIO = 0.2
# 없는 영역의 벽 온도 바닥값 (영역 길이와 따라가기 계수).
const THREE_ZONE_WALL_FLOOR = 1.0e-6
# Colburn 기본 계수 (a, b, c): 액체, 혼합, 증기.
const THREE_ZONE_COLBURN_DEFAULT = ((0.023, 0.8, 0.33), (0.05, 0.8, 0.33), (0.023, 0.8, 0.33))

"""
    ThreeZonePipe2P(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, elevation_gain_m=0, gravity_m_s2=9.81,
        added_length_m=0.1, roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64,
        external_heat_coefficient=100, wall_thickness_m=0, wall_conductivity=390, wall_specific_heat=390,
        wall_density=9000, external_fin_ratio=0, external_fin_efficiency=0.5, internal_fin_ratio=0,
        internal_fin_efficiency=0.5, heat_coefficient_spec=:gnielinski, colburn_liquid=[0.023, 0.8, 0.33],
        colburn_mixture=[0.05, 0.8, 0.33], colburn_vapor=[0.023, 0.8, 0.33], laminar_nusselt=3.66,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6,
        initial_mass_flow_kg_s=0)

3-Zone Pipe (2P)다. 포트 (A, A 에너지, B, B 에너지, H). H는 환경 온도 T_H다 (벽은 블록 안). 출력은 길이 분율
(z_L, z_M, z_V) 셋이다. V = S L, S_W = 4 S L/D. 상태 (1) p, (2) u_in, (3) u_out, (4) M, (5) ṁ_f, (6–8) U_L,f, U_M,f, U_V,f,
(9) z_L,f, (10) z_V,f, (11–13) T_WL, T_WM, T_WV. 내부 미지수: 포트마다 [ṁ_X, Φ_X, u*_X], 마지막에 Q_H.
"입구"는 흐름이 들어오는 쪽이다. h_in, h_out은 u_in, u_out의 엔탈피, s = 1 (h_out ≥ h_in) 또는 −1.
- 영역 물성 (`three_zone_properties`): 단상 영역의 양 끝은 (입구 또는 출구)와 포화점이다. k, Pr, μ는 양 끝 ũ 평균에서
  (μ = ν/v 표), c_p = k Pr/μ, ρ = 양 끝 1/v 평균. 혼합 ρ_M = ln(v_b/v_a)/(v_b − v_a), ᾱ = (ρ_l − ρ_M)/(ρ_l − ρ_g),
  μ_M = (1 − ᾱ) μ_l + ᾱ μ_g. 밀도 기울기: 단상은 양 끝 평균, 혼합은 포화값의 ᾱ 가중 평균.
- 영역 길이 (`three_zone_lengths`): a = S_W/ṁ_f, y = s (T* − T_s) (T*는 가상 벽 온도). 혼합 z_M = Δh_M/(U_M,f a y),
  단상 N = min(U_f a/c_p, 15), 혼합 앞 z = ln(1 + Δh/(c_p y))/N, 혼합 뒤 z = −ln(1 − Δh/(c_p y))/N. Σz = 1인 y를 푼다.
- 거름: dṁ_f/dt = ṁ_Q − ṁ_f, dU_i,f/dt = U_i − U_i,f, dz_f/dt = z − z_f (시간 상수 1 s), ṁ_Q = max(ṁ_A, ṁ_B, 0).
- 열 계수: 1/α_E = D ln(1 + t_w/D)/k_w + 1/(α_ext (1 + η_ext s_ext)), α_i = Nu_i k_i/D (1 + η_int s_int),
  U_i = 1/(1/α_i + 1/α_E). 단상 Gnielinski (Re₁ = max(Re, 1000), Haaland) 또는 Colburn, 혼합
  Nu = a Re_l^b Pr_l^c I, I = [(r x_b + 1)^(1+b) − (r x_a + 1)^(1+b)]/((1 + b) r (x_b − x_a)), r = √(v_g/v_l) − 1. 모두 Nu_lam 이상.
- 열량 (순간 ṁ_Q, K_i = U_i (t_w = 0) 또는 α_i): 단상 Q_i = ṁ c_p (T_w,i − T_1,i)(1 − exp(−z_i S_W K_i/(ṁ c_p))),
  혼합 Q_M = z_M S_W K_M (T_w,M − T_s), 전도 z_i S_W K_c (T_w,i − T_out) (K_c = k_g/D 또는 1/(D/k_g + 1/α_E)).
  t_w = 0이면 T_w,i = T_H, Q_H = Σ Q_i. 아니면 Q_H = Σ α_E z_i S_W (T_H − T_w,i).
- 벽 (t_w > 0): C_W = c_w ρ_w S_W (t_w + t_w²/D), q_i = α_E z_i S_W (T_H − T_w,i) − Q_i, w = z − z_f (1/s),
  (z_L + ε) dT_WL/dt = q_L/C_W + max(w_L, 0)(T_WM − T_WL) + ε (T_WM − T_WL) (증기도 같은 꼴),
  (z_M + ε) dT_WM/dt = q_M/C_W + max(−w_L, 0)(T_WL − T_WM) + max(−w_V, 0)(T_WV − T_WM) + ε (T_이웃 − T_WM), ε = 1e-6.
- 운동량 (관성 없음): p_X − p = |1/ρ_I − v*_X| ṁ_X|ṁ_X|/S² + Δp_f(ṁ_X) ± ρ_I g Δz/2 (A +, B −), ρ_I = M/V,
  v*_X = v(u*_X, p_X), u*_X + p_X v*_X + (ṁ_X v*_X/S)²/2 = h̄ + (ṁ_X/(ρ_I S))²/2, h̄ = 영역 양 끝 엔탈피 평균의 z 가중합.
  Δp_f는 μ = Σ z_i μ_i의 층류·난류 섞기 (`Pipe2P`와 같은 꼴, L + L_add).
- 포트 에너지: Foundation 2P 포트 대류, 관 쪽 전엔탈피 h_out + (ṁ_X v_out/S)²/2 (두 포트 모두 출구 상태).
- 보존식: dM/dt = ṁ_A + ṁ_B, M du_out/dt = Φ_A + Φ_B + Q_F − (ṁ_A + ṁ_B) u_out − (ṁ_A − ṁ_B) g Δz/2,
  0.2 M du_in/dt = Σ max(ṁ_X, 0)(u_X − u_in) (u_X는 포트 절점), V [ρ_p dp/dt + ρ_u (du_out/dt)′] = ṁ_A + ṁ_B +
  (M − V Σ z_i ρ_i)/(1 s) ((du_out/dt)′는 높이 차 항을 뺀 값).
시작값: u_in = u_out = u₀ (energy_spec), M = V Σ z ρ, ṁ_f = initial_mass_flow_kg_s (Simscape는 t = 0 순간 유량),
T_WL = min(T₀, T_s), T_WM = T_s, T_WV = max(T₀, T_s).
검사: 길이·면적·지름·α_ext·Nu_lam·f_s > 0, L_add, t_w, ε, 핀 비 ≥ 0, Re_tur > Re_lam > 1, Colburn 계수 > 0.
"""
struct ThreeZonePipe2P <: Component
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    elevation_gain_m::Float64
    gravity_m_s2::Float64
    added_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    external_heat_coefficient::Float64
    wall_thickness_m::Float64
    wall_conductivity::Float64
    wall_heat_capacity_J_K::Float64
    external_fin_factor::Float64
    internal_fin_factor::Float64
    colburn::Bool
    colburn_coefficients::NTuple{3, NTuple{3, Float64}}
    laminar_nusselt::Float64
    energy_spec::Symbol
    initial_energy_value::Float64
    initial_pressure_Pa::Float64
    initial_mass_flow_kg_s::Float64
    dynamic_viscosity_Pa_s::Matrix{Float64}
    fluid::TwoPhaseFluid
end

# 표의 격자마다 μ = ν/v [Pa·s]다 (Simscape는 μ 표를 먼저 만든 뒤 보간한다).
three_zone_viscosity_table(fluid::TwoPhaseFluid) = fluid.kinematic_viscosity_m2_s ./ fluid.specific_volume_m3_kg

function three_zone_colburn(values, name)
    if length(values) != 3
        throw(ArgumentError("$(name) must have three entries [a, b, c]"))
    end
    return ntuple(k -> positive_liquid_parameter(values[k], name), 3)
end

function ThreeZonePipe2P(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, elevation_gain_m=0, gravity_m_s2=9.81,
        added_length_m=0.1, roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64,
        external_heat_coefficient=100, wall_thickness_m=0, wall_conductivity=390, wall_specific_heat=390,
        wall_density=9000, external_fin_ratio=0, external_fin_efficiency=0.5, internal_fin_ratio=0,
        internal_fin_efficiency=0.5, heat_coefficient_spec=:gnielinski, colburn_liquid=[0.023, 0.8, 0.33],
        colburn_mixture=[0.05, 0.8, 0.33], colburn_vapor=[0.023, 0.8, 0.33], laminar_nusselt=3.66,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6,
        initial_mass_flow_kg_s=0)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    elevation_gain_m = liquid_parameter(elevation_gain_m, :elevation_gain_m)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    roughness_m = liquid_parameter(roughness_m, :roughness_m)
    wall_thickness_m = liquid_parameter(wall_thickness_m, :wall_thickness_m)
    external_fin_ratio = liquid_parameter(external_fin_ratio, :external_fin_ratio)
    internal_fin_ratio = liquid_parameter(internal_fin_ratio, :internal_fin_ratio)
    if added_length_m < 0 || roughness_m < 0 || wall_thickness_m < 0 || external_fin_ratio < 0 || internal_fin_ratio < 0
        throw(ArgumentError("added length, roughness, wall thickness and fin ratios must be nonnegative"))
    end
    laminar_reynolds = liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if laminar_reynolds <= 1 || turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("Reynolds limits must satisfy 1 < laminar_reynolds < turbulent_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    external_heat_coefficient = positive_liquid_parameter(external_heat_coefficient, :external_heat_coefficient)
    wall_conductivity = positive_liquid_parameter(wall_conductivity, :wall_conductivity)
    wall_specific_heat = positive_liquid_parameter(wall_specific_heat, :wall_specific_heat)
    wall_density = positive_liquid_parameter(wall_density, :wall_density)
    external_fin_efficiency = liquid_parameter(external_fin_efficiency, :external_fin_efficiency)
    internal_fin_efficiency = liquid_parameter(internal_fin_efficiency, :internal_fin_efficiency)
    heat_coefficient_spec = liquid_choice(heat_coefficient_spec, :heat_coefficient_spec, (:gnielinski, :colburn))
    coefficients = (three_zone_colburn(colburn_liquid, :colburn_liquid),
        three_zone_colburn(colburn_mixture, :colburn_mixture), three_zone_colburn(colburn_vapor, :colburn_vapor))
    laminar_nusselt = positive_liquid_parameter(laminar_nusselt, :laminar_nusselt)
    energy_spec, energy_value = two_phase_initial_energy_parameter(energy_spec, initial_temperature_K,
        initial_quality, initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    # Haaland 식의 거칠기 항 (ε/(3.7 D))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    wall_area_m2 = 4 * area_m2 * length_m / hydraulic_diameter_m
    wall_heat_capacity = wall_specific_heat * wall_density * wall_area_m2 *
        (wall_thickness_m + wall_thickness_m^2 / hydraulic_diameter_m)
    fluid = DEFAULT_TWO_PHASE_FLUID
    return ThreeZonePipe2P(length_m, area_m2, hydraulic_diameter_m, elevation_gain_m, gravity_m_s2, added_length_m,
        roughness_term, laminar_reynolds, turbulent_reynolds, shape_factor, external_heat_coefficient, wall_thickness_m,
        wall_conductivity, wall_heat_capacity, 1 + external_fin_efficiency * external_fin_ratio,
        1 + internal_fin_efficiency * internal_fin_ratio, heat_coefficient_spec === :colburn, coefficients,
        laminar_nusselt, energy_spec, energy_value, initial_pressure_Pa, initial_mass_flow_kg_s,
        three_zone_viscosity_table(fluid), fluid)
end

function with_domain_parameters(pipe::ThreeZonePipe2P, port_parameters)
    fluid = port_parameters[1]
    return ThreeZonePipe2P(pipe.length_m, pipe.area_m2, pipe.hydraulic_diameter_m, pipe.elevation_gain_m,
        pipe.gravity_m_s2, pipe.added_length_m, pipe.roughness_term, pipe.laminar_reynolds, pipe.turbulent_reynolds,
        pipe.shape_factor, pipe.external_heat_coefficient, pipe.wall_thickness_m, pipe.wall_conductivity,
        pipe.wall_heat_capacity_J_K, pipe.external_fin_factor, pipe.internal_fin_factor, pipe.colburn,
        pipe.colburn_coefficients, pipe.laminar_nusselt, pipe.energy_spec, pipe.initial_energy_value,
        pipe.initial_pressure_Pa, pipe.initial_mass_flow_kg_s, three_zone_viscosity_table(fluid), fluid)
end

port_domains(::ThreeZonePipe2P) = THREE_ZONE_PIPE_PORTS
port_node_suffixes(::ThreeZonePipe2P) = THREE_ZONE_PIPE_SUFFIXES
component_states(::ThreeZonePipe2P) = 13
component_internals(::ThreeZonePipe2P) = 7
component_outputs(::ThreeZonePipe2P) = 3
has_state_dependent_coefficients(::ThreeZonePipe2P) = true
is_linear(::ThreeZonePipe2P) = false

function limit_newton_step!(::ThreeZonePipe2P, view, p, step)
    clip_two_phase_energy_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    clip_newton_step!(step, view.internals[6], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    return nothing
end

three_zone_wall_area(pipe::ThreeZonePipe2P) = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
three_zone_volume(pipe::ThreeZonePipe2P) = pipe.area_m2 * pipe.length_m
three_zone_has_wall(pipe::ThreeZonePipe2P) = pipe.wall_thickness_m > 0

# 표 값 (끝값 외삽): 열전도율, Prandtl 수, 동점성 μ.
@inline three_zone_lookup(fluid, table, unorm, p) =
    two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, table, unorm, p)

# 정압 비열 c_p = k Pr/μ [J/(kg·K)].
@inline function three_zone_heat_capacity(pipe::ThreeZonePipe2P, unorm, p)
    fluid = pipe.fluid
    conductivity = three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, p)
    prandtl = three_zone_lookup(fluid, fluid.prandtl, unorm, p)
    return conductivity * prandtl / three_zone_lookup(fluid, pipe.dynamic_viscosity_Pa_s, unorm, p)
end

# 내부 에너지 u에서의 밀도 기울기 ((∂ρ/∂p)_u, (∂ρ/∂u)_p).
@inline function three_zone_density_slopes(fluid, u, p)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_density_slopes(fluid, unorm, p)
end

# 혼합 영역 밀도 ρ_M = ln(v_b/v_a)/(v_b − v_a) [kg/m³].
@inline function three_zone_mixture_density(low_quality, high_quality, liquid_volume, vapor_volume)
    low_volume = liquid_volume + low_quality * (vapor_volume - liquid_volume)
    high_volume = liquid_volume + high_quality * (vapor_volume - liquid_volume)
    if high_volume - low_volume > 1e-9 * high_volume
        return log(high_volume / low_volume) / (high_volume - low_volume)
    end
    return 2 / (low_volume + high_volume)
end

"""
    three_zone_properties(pipe, inlet_energy, outlet_energy, p)

세 영역의 물성 (NamedTuple)이다: 입구·출구의 ũ, v, h, T, 포화값, 영역 밀도·점성·밀도 기울기, 단상 c_p.
"""
function three_zone_properties(pipe::ThreeZonePipe2P, inlet_energy, outlet_energy, p)
    fluid = pipe.fluid
    inlet_unorm, liquid_energy, vapor_energy = two_phase_normalized_energy(fluid, inlet_energy, p)
    outlet_unorm, _, _ = two_phase_normalized_energy(fluid, outlet_energy, p)
    low_unorm = min(inlet_unorm, outlet_unorm)
    high_unorm = max(inlet_unorm, outlet_unorm)
    low_energy = min(inlet_energy, outlet_energy)
    high_energy = max(inlet_energy, outlet_energy)
    liquid_volume = two_phase_specific_volume(fluid, 0.0, p)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, p)
    inlet_volume = two_phase_specific_volume(fluid, inlet_unorm, p)
    outlet_volume = two_phase_specific_volume(fluid, outlet_unorm, p)

    # 단상 영역의 평균 ũ와 밀도 (양 끝 평균).
    liquid_unorm = (min(low_unorm, 0.0) + min(high_unorm, 0.0)) / 2
    vapor_unorm = (max(low_unorm, 1.0) + max(high_unorm, 1.0)) / 2
    liquid_density = (1 / two_phase_specific_volume(fluid, min(low_unorm, 0.0), p) +
        1 / two_phase_specific_volume(fluid, min(high_unorm, 0.0), p)) / 2
    vapor_density = (1 / two_phase_specific_volume(fluid, max(low_unorm, 1.0), p) +
        1 / two_phase_specific_volume(fluid, max(high_unorm, 1.0), p)) / 2
    # 혼합 영역의 밀도와 평균 기공률.
    low_quality = clamp(low_unorm, 0.0, 1.0)
    high_quality = clamp(high_unorm, 0.0, 1.0)
    mixture_density = three_zone_mixture_density(low_quality, high_quality, liquid_volume, vapor_volume)
    void_fraction = (1 / liquid_volume - mixture_density) / (1 / liquid_volume - 1 / vapor_volume)
    # 점성.
    viscosity_table = pipe.dynamic_viscosity_Pa_s
    liquid_viscosity = three_zone_lookup(fluid, viscosity_table, liquid_unorm, p)
    vapor_viscosity = three_zone_lookup(fluid, viscosity_table, vapor_unorm, p)
    mixture_viscosity = (1 - void_fraction) * three_zone_lookup(fluid, viscosity_table, 0.0, p) +
        void_fraction * three_zone_lookup(fluid, viscosity_table, 1.0, p)
    # 밀도 기울기.
    liquid_low = three_zone_density_slopes(fluid, min(low_energy, liquid_energy), p)
    liquid_high = three_zone_density_slopes(fluid, min(high_energy, liquid_energy), p)
    vapor_low = three_zone_density_slopes(fluid, max(low_energy, vapor_energy), p)
    vapor_high = three_zone_density_slopes(fluid, max(high_energy, vapor_energy), p)
    saturated_liquid = three_zone_density_slopes(fluid, liquid_energy, p)
    saturated_vapor = three_zone_density_slopes(fluid, vapor_energy, p)
    liquid_slopes = ((liquid_low[1] + liquid_high[1]) / 2, (liquid_low[2] + liquid_high[2]) / 2)
    vapor_slopes = ((vapor_low[1] + vapor_high[1]) / 2, (vapor_low[2] + vapor_high[2]) / 2)
    mixture_slopes = ((1 - void_fraction) * saturated_liquid[1] + void_fraction * saturated_vapor[1],
        (1 - void_fraction) * saturated_liquid[2] + void_fraction * saturated_vapor[2])
    return (inlet_unorm=inlet_unorm, outlet_unorm=outlet_unorm, low_quality=low_quality, high_quality=high_quality,
        liquid_unorm=liquid_unorm, vapor_unorm=vapor_unorm, liquid_volume=liquid_volume, vapor_volume=vapor_volume,
        liquid_enthalpy=liquid_energy + p * liquid_volume, vapor_enthalpy=vapor_energy + p * vapor_volume,
        saturation_temperature=two_phase_temperature(fluid, 0.0, p), outlet_volume=outlet_volume,
        inlet_enthalpy=inlet_energy + p * inlet_volume, outlet_enthalpy=outlet_energy + p * outlet_volume,
        inlet_temperature=two_phase_temperature(fluid, inlet_unorm, p),
        outlet_temperature=two_phase_temperature(fluid, outlet_unorm, p),
        densities=(liquid_density, mixture_density, vapor_density),
        viscosities=(liquid_viscosity, mixture_viscosity, vapor_viscosity),
        slopes=(liquid_slopes, mixture_slopes, vapor_slopes),
        liquid_heat_capacity=three_zone_heat_capacity(pipe, liquid_unorm, p),
        vapor_heat_capacity=three_zone_heat_capacity(pipe, vapor_unorm, p))
end

# 벽 쪽 열전달 계수 α_E [W/(m²·K)].
@inline function three_zone_external_coefficient(pipe::ThreeZonePipe2P)
    resistance = 1 / (pipe.external_heat_coefficient * pipe.external_fin_factor)
    if three_zone_has_wall(pipe)
        diameter = pipe.hydraulic_diameter_m
        resistance += diameter * log(1 + pipe.wall_thickness_m / diameter) / pipe.wall_conductivity
    end
    return 1 / resistance
end

# 단상 영역의 유체 쪽 열전달 계수 [W/(m²·K)] (핀 포함). k는 영역 번호 (1 액체, 3 증기).
@inline function three_zone_single_phase_coefficient(pipe::ThreeZonePipe2P, zone, mass_flow, p, k)
    fluid = pipe.fluid
    diameter = pipe.hydraulic_diameter_m
    unorm = k == 1 ? zone.liquid_unorm : zone.vapor_unorm
    reynolds = mass_flow * diameter / (pipe.area_m2 * zone.viscosities[k])
    prandtl = three_zone_lookup(fluid, fluid.prandtl, unorm, p)
    if pipe.colburn
        a, b, c = pipe.colburn_coefficients[k]
        nusselt = a * reynolds^b * prandtl^c
    else
        clipped = reynolds
        if clipped < 1000
            clipped = 1000 + zero(reynolds)
        end
        friction = two_phase_haaland(clipped, pipe.roughness_term)
        nusselt = friction / 8 * (clipped - 1000) * prandtl /
            (1 + 12.7 * sqrt(friction / 8) * (prandtl^(2 / 3) - 1))
    end
    if nusselt < pipe.laminar_nusselt
        nusselt = pipe.laminar_nusselt + zero(nusselt)
    end
    return nusselt * three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, p) / diameter * pipe.internal_fin_factor
end

# 혼합 영역의 유체 쪽 열전달 계수 [W/(m²·K)] (핀 포함).
@inline function three_zone_mixture_coefficient(pipe::ThreeZonePipe2P, zone, mass_flow, p)
    fluid = pipe.fluid
    a, b, c = pipe.colburn ? pipe.colburn_coefficients[2] : THREE_ZONE_COLBURN_DEFAULT[2]
    ratio = sqrt(zone.vapor_volume / zone.liquid_volume) - 1
    low = zone.low_quality
    high = zone.high_quality
    if high - low > 1e-7
        integral = ((ratio * high + 1)^(1 + b) - (ratio * low + 1)^(1 + b)) / ((1 + b) * ratio * (high - low))
    else
        integral = (ratio * (low + high) / 2 + 1)^b
    end
    liquid_viscosity = three_zone_lookup(fluid, pipe.dynamic_viscosity_Pa_s, 0.0, p)
    reynolds = mass_flow * pipe.hydraulic_diameter_m / (pipe.area_m2 * liquid_viscosity)
    nusselt = a * reynolds^b * three_zone_lookup(fluid, fluid.prandtl, 0.0, p)^c * integral
    if nusselt < pipe.laminar_nusselt
        nusselt = pipe.laminar_nusselt + zero(nusselt)
    end
    return nusselt * three_zone_lookup(fluid, fluid.conductivity_W_mK, 0.0, p) / pipe.hydraulic_diameter_m *
        pipe.internal_fin_factor
end

"""
    three_zone_coefficients(pipe, zone, mass_flow, p) -> (α, U)

영역 (액체, 혼합, 증기)의 유체 쪽 계수 α와 총괄 계수 U = 1/(1/α + 1/α_E) [W/(m²·K)]다.
"""
@inline function three_zone_coefficients(pipe::ThreeZonePipe2P, zone, mass_flow, p)
    fluid_side = (three_zone_single_phase_coefficient(pipe, zone, mass_flow, p, 1),
        three_zone_mixture_coefficient(pipe, zone, mass_flow, p),
        three_zone_single_phase_coefficient(pipe, zone, mass_flow, p, 3))
    external = three_zone_external_coefficient(pipe)
    overall = ntuple(k -> 1 / (1 / fluid_side[k] + 1 / external), 3)
    return fluid_side, overall
end

# 단상 영역 길이 (혼합 영역 앞이면 upstream).
@inline function three_zone_single_length(ntu, heat_capacity, enthalpy_change, y, upstream)
    if enthalpy_change <= 0
        return 0.0
    end
    if upstream
        return log1p(enthalpy_change / (heat_capacity * y)) / ntu
    end
    remainder = 1 - enthalpy_change / (heat_capacity * y)
    if remainder <= 0
        return 1e12
    end
    return -log(remainder) / ntu
end

"""
    three_zone_lengths(pipe, zone, filtered_coefficients, filtered_flow)

영역 길이 분율 (z_L, z_M, z_V)다. 가상 벽 온도 y = s (T* − T_s)를 ln y의 이분법으로 풀어 Σz = 1로 만든다.
"""
function three_zone_lengths(pipe::ThreeZonePipe2P, zone, filtered_coefficients, filtered_flow)
    inlet_enthalpy = zone.inlet_enthalpy
    outlet_enthalpy = zone.outlet_enthalpy
    heating = outlet_enthalpy >= inlet_enthalpy
    low = min(inlet_enthalpy, outlet_enthalpy)
    high = max(inlet_enthalpy, outlet_enthalpy)
    liquid_enthalpy = zone.liquid_enthalpy
    vapor_enthalpy = zone.vapor_enthalpy
    liquid_change = max(0.0, min(high, liquid_enthalpy) - low)
    vapor_change = max(0.0, high - max(low, vapor_enthalpy))
    mixture_change = max(0.0, min(high, vapor_enthalpy) - max(low, liquid_enthalpy))
    zone_count = (liquid_change > 0) + (mixture_change > 0) + (vapor_change > 0)
    if zone_count <= 1
        if liquid_change > 0
            return (1.0, 0.0, 0.0)
        elseif vapor_change > 0
            return (0.0, 0.0, 1.0)
        elseif mixture_change > 0
            return (0.0, 1.0, 0.0)
        elseif inlet_enthalpy < liquid_enthalpy
            return (1.0, 0.0, 0.0)
        elseif inlet_enthalpy > vapor_enthalpy
            return (0.0, 0.0, 1.0)
        end
        return (0.0, 1.0, 0.0)
    end
    area_per_flow = three_zone_wall_area(pipe) / max(filtered_flow, 1e-9)
    liquid_capacity = zone.liquid_heat_capacity
    vapor_capacity = zone.vapor_heat_capacity
    liquid_ntu = min(filtered_coefficients[1] * area_per_flow / liquid_capacity, THREE_ZONE_MAXIMUM_NTU)
    vapor_ntu = min(filtered_coefficients[3] * area_per_flow / vapor_capacity, THREE_ZONE_MAXIMUM_NTU)
    # 가열이면 액체가 혼합 앞, 냉각이면 증기가 혼합 앞이다.
    lengths(y) = (three_zone_single_length(liquid_ntu, liquid_capacity, liquid_change, y, heating),
        mixture_change / (filtered_coefficients[2] * area_per_flow * y),
        three_zone_single_length(vapor_ntu, vapor_capacity, vapor_change, y, !heating))
    # 혼합 뒤 단상 영역은 y > Δh/c_p여야 한다.
    base = 0.0
    if !heating
        base = max(base, liquid_change / liquid_capacity)
    end
    if heating
        base = max(base, vapor_change / vapor_capacity)
    end
    low_log = -60.0
    high_log = 20.0
    for _ in 1:90
        middle = (low_log + high_log) / 2
        if sum(lengths(base + exp(middle))) > 1
            low_log = middle
        else
            high_log = middle
        end
    end
    fractions = lengths(base + exp((low_log + high_log) / 2))
    total = sum(fractions)
    return (fractions[1] / total, fractions[2] / total, fractions[3] / total)
end

# 평균 엔탈피 h̄ = Σ z_i (영역 양 끝 엔탈피 평균) [J/kg].
@inline function three_zone_mean_enthalpy(zone, lengths)
    low = min(zone.inlet_enthalpy, zone.outlet_enthalpy)
    high = max(zone.inlet_enthalpy, zone.outlet_enthalpy)
    liquid = zone.liquid_enthalpy
    vapor = zone.vapor_enthalpy
    return lengths[1] * (min(low, liquid) + min(high, liquid)) / 2 +
        lengths[2] * (clamp(low, liquid, vapor) + clamp(high, liquid, vapor)) / 2 +
        lengths[3] * (max(low, vapor) + max(high, vapor)) / 2
end

# 마찰 압력 손실 Δp_f [Pa] (`Pipe2P`와 같은 층류·난류 섞기). density는 ρ_I, viscosity는 Σ z μ.
@inline function three_zone_friction(pipe::ThreeZonePipe2P, mass_flow, density, viscosity)
    diameter = pipe.hydraulic_diameter_m
    area = pipe.area_m2
    effective_length = pipe.length_m + pipe.added_length_m
    reynolds = abs(mass_flow) * diameter / (area * viscosity)
    laminar = pipe.shape_factor * viscosity * mass_flow * effective_length / (4 * density * diameter^2 * area)
    clipped = reynolds
    if clipped < 1
        clipped = one(reynolds)
    end
    turbulent = two_phase_haaland(clipped, pipe.roughness_term) * mass_flow * abs(mass_flow) * effective_length /
        (4 * density * diameter * area^2)
    return smooth_blend(laminar, turbulent, pipe.laminar_reynolds, pipe.turbulent_reynolds, reynolds)
end

"""
    three_zone_heat(pipe, zone, lengths, mass_flow, external_temperature, wall_temperatures, p)

(영역 열량 Q_L, Q_M, Q_V (전도 포함), 환경에서 들어오는 Q_H) [W]다. mass_flow는 ṁ_Q (1e-12 아래로 자름).
"""
@inline function three_zone_heat(pipe::ThreeZonePipe2P, zone, lengths, mass_flow, external_temperature,
        wall_temperatures, p)
    fluid = pipe.fluid
    flow = mass_flow
    if flow < 1e-12
        flow = 1e-12 + zero(mass_flow)
    end
    fluid_side, overall = three_zone_coefficients(pipe, zone, flow, p)
    has_wall = three_zone_has_wall(pipe)
    if has_wall
        coefficients = fluid_side
        temperatures = wall_temperatures
    else
        coefficients = overall
        temperatures = (external_temperature, external_temperature, external_temperature)
    end
    wall_area = three_zone_wall_area(pipe)
    saturation = zone.saturation_temperature
    heating = zone.outlet_enthalpy >= zone.inlet_enthalpy
    # 단상 영역의 들어오는 온도: 첫 영역이면 입구 온도, 아니면 포화 온도.
    liquid_start = zone.inlet_temperature
    vapor_start = zone.inlet_temperature
    if !heating && lengths[2] + lengths[3] > 0
        liquid_start = saturation
    end
    if heating && lengths[1] + lengths[2] > 0
        vapor_start = saturation
    end
    liquid_heat = zero(flow * external_temperature)
    if lengths[1] > 0
        capacity = flow * zone.liquid_heat_capacity
        liquid_heat = capacity * (temperatures[1] - liquid_start) *
            (1 - exp(-lengths[1] * wall_area * coefficients[1] / capacity))
    end
    vapor_heat = zero(flow * external_temperature)
    if lengths[3] > 0
        capacity = flow * zone.vapor_heat_capacity
        vapor_heat = capacity * (temperatures[3] - vapor_start) *
            (1 - exp(-lengths[3] * wall_area * coefficients[3] / capacity))
    end
    mixture_heat = lengths[2] * wall_area * coefficients[2] * (temperatures[2] - saturation)
    # 전도 항 (포화 증기 열전도율).
    conduction = three_zone_lookup(fluid, fluid.conductivity_W_mK, 1.0, p) / pipe.hydraulic_diameter_m
    external = three_zone_external_coefficient(pipe)
    if has_wall
        conductance = wall_area * conduction
    else
        conductance = wall_area / (1 / conduction + 1 / external)
    end
    outlet = zone.outlet_temperature
    heats = (liquid_heat + conductance * lengths[1] * (temperatures[1] - outlet),
        mixture_heat + conductance * lengths[2] * (temperatures[2] - outlet),
        vapor_heat + conductance * lengths[3] * (temperatures[3] - outlet))
    if has_wall
        external_heat = external * wall_area * (lengths[1] * (external_temperature - temperatures[1]) +
            lengths[2] * (external_temperature - temperatures[2]) + lengths[3] * (external_temperature - temperatures[3]))
    else
        external_heat = heats[1] + heats[2] + heats[3]
    end
    return heats, external_heat
end

# 상태에서 영역 물성과 길이를 만든다.
@inline function three_zone_state(pipe::ThreeZonePipe2P, states)
    zone = three_zone_properties(pipe, states[2], states[3], states[1])
    lengths = three_zone_lengths(pipe, zone, (states[6], states[7], states[8]), states[5])
    return zone, lengths
end

# ṁ_Q = max(ṁ_A, ṁ_B, 0).
@inline function three_zone_heat_flow(flow_a, flow_b)
    flow = flow_a
    if flow_b > flow
        flow = flow_b
    end
    if flow < 0
        flow = zero(flow)
    end
    return flow
end

function initial_states(pipe::ThreeZonePipe2P)
    fluid = pipe.fluid
    pressure = pipe.initial_pressure_Pa
    energy = two_phase_reservoir_energy(fluid, pressure, pipe.energy_spec, pipe.initial_energy_value)
    zone = three_zone_properties(pipe, energy, energy, pressure)
    flow = pipe.initial_mass_flow_kg_s
    _, overall = three_zone_coefficients(pipe, zone, max(flow, 1e-12), pressure)
    lengths = three_zone_lengths(pipe, zone, overall, max(flow, 0.0))
    mass = three_zone_volume(pipe) * sum(lengths .* zone.densities)
    temperature = zone.inlet_temperature
    saturation = zone.saturation_temperature
    return [pressure, energy, energy, mass, max(flow, 0.0), overall..., lengths[1], lengths[3],
        min(temperature, saturation), saturation, max(temperature, saturation)]
end

function initial_internals(pipe::ThreeZonePipe2P)
    energy = two_phase_reservoir_energy(pipe.fluid, pipe.initial_pressure_Pa, pipe.energy_spec,
        pipe.initial_energy_value)
    return [0.0, 0.0, energy, 0.0, 0.0, energy, 0.0]
end

@inline three_zone_states(point, view) = ntuple(k -> state(point, view, k), 13)

@inline function evaluate!(residual, jacobian, pipe::ThreeZonePipe2P, view, point, mode)
    fluid = pipe.fluid
    states = three_zone_states(point, view)
    pressure = states[1]
    mass = states[4]
    zone, lengths = three_zone_state(pipe, states)
    volume = three_zone_volume(pipe)
    density = mass / volume
    viscosity = lengths[1] * zone.viscosities[1] + lengths[2] * zone.viscosities[2] +
        lengths[3] * zone.viscosities[3]
    mean_enthalpy = three_zone_mean_enthalpy(zone, lengths)
    area = pipe.area_m2
    hydrostatic = density * pipe.gravity_m_s2 * pipe.elevation_gain_m / 2
    internals = view.internals
    for k in 1:2
        mass_port = 2 * k - 1
        energy_port = 2 * k
        flow_column = internals[3 * k - 2]
        energy_column = internals[3 * k - 1]
        star_column = internals[3 * k]
        columns = (port_node(view, mass_port), port_node(view, energy_port), flow_column, energy_column, star_column)
        values = (across(point, view, mass_port), across(point, view, energy_port), point.z[flow_column],
            point.z[energy_column], point.z[star_column])
        port_pressure, port_energy, mass_flow, energy_flow, star_energy = seed_duals(values)

        add_flow!(residual, view, mass_port, mass_flow.value)
        add_flow!(residual, view, energy_port, energy_flow.value)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        # 운동량: p_X − p = |1/ρ_I − v*| ṁ|ṁ|/S² + Δp_f ± ρ_I g Δz/2.
        star_unorm, _, _ = two_phase_normalized_energy(fluid, star_energy, port_pressure)
        star_volume = two_phase_specific_volume(fluid, star_unorm, port_pressure)
        side = k == 1 ? 1.0 : -1.0
        momentum = abs(1 / density - star_volume) * mass_flow * abs(mass_flow) / area^2 +
            three_zone_friction(pipe, mass_flow, density, viscosity) + side * hydrostatic - (port_pressure - pressure)
        # v*: u* + p_X v* + (ṁ v*/S)²/2 = h̄ + (ṁ/(ρ_I S))²/2.
        flux_square = (mass_flow / area)^2
        star_equation = star_energy + port_pressure * star_volume + flux_square * star_volume^2 / 2 -
            mean_enthalpy - flux_square / density^2 / 2
        # 포트 대류: 관 쪽 전엔탈피는 출구 상태.
        inner_total_enthalpy = zone.outlet_enthalpy + (mass_flow * zone.outlet_volume / area)^2 / 2
        energy_equation = two_phase_port_convection(fluid, area, port_pressure, port_energy, mass_flow, energy_flow,
            inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, star_column), columns,
            (momentum, energy_equation, star_equation))
    end
    # 환경 열 Q_H (T_H, ṁ_A, ṁ_B의 함수).
    heat_port = 5
    heat_column = internals[7]
    flow_columns = (internals[1], internals[4])
    columns = (port_node(view, heat_port), flow_columns...)
    external_temperature, flow_a, flow_b = seed_duals((across(point, view, heat_port), point.z[flow_columns[1]],
        point.z[flow_columns[2]]))
    walls = (states[11], states[12], states[13])
    _, external_heat = three_zone_heat(pipe, zone, lengths, three_zone_heat_flow(flow_a, flow_b), external_temperature,
        walls, pressure)
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += point.z[heat_column]
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    stamp_dual_rows!(residual, jacobian, (heat_column,), columns, (-external_heat,))
    return nothing
end

"""
    three_zone_rates(pipe, states, flows, energy_flows, port_energies, external_temperature)

13개 상태의 미분 (튜플)과 영역 길이, 유체 열 Q_F, 환경 열 Q_H다. flows, energy_flows, port_energies는 포트 (A, B)의
ṁ, Φ, 절점 u다.
"""
function three_zone_rates(pipe::ThreeZonePipe2P, states, flows, energy_flows, port_energies, external_temperature)
    pressure = states[1]
    inlet_energy = states[2]
    outlet_energy = states[3]
    mass = states[4]
    zone, lengths = three_zone_state(pipe, states)
    volume = three_zone_volume(pipe)
    heat_flow = three_zone_heat_flow(flows[1], flows[2])
    walls = (states[11], states[12], states[13])
    heats, external_heat = three_zone_heat(pipe, zone, lengths, heat_flow, external_temperature, walls, pressure)
    fluid_heat = heats[1] + heats[2] + heats[3]
    net_flow = flows[1] + flows[2]
    elevation_work = (flows[1] - flows[2]) / 2 * pipe.gravity_m_s2 * pipe.elevation_gain_m

    # 출구 에너지와 압력.
    outlet_rate = (energy_flows[1] + energy_flows[2] + fluid_heat - net_flow * outlet_energy - elevation_work) / mass
    pressure_slope = 0.0
    energy_slope = 0.0
    zone_density = 0.0
    for k in 1:3
        pressure_slope += lengths[k] * zone.slopes[k][1]
        energy_slope += lengths[k] * zone.slopes[k][2]
        zone_density += lengths[k] * zone.densities[k]
    end
    pressure_rate = ((net_flow + (mass - volume * zone_density) / THREE_ZONE_FILTER_TIME_S) / volume -
        energy_slope * (outlet_rate + elevation_work / mass)) / pressure_slope
    # 입구 상태: 들어오는 포트 절점의 u를 따라간다.
    inlet_rate = 0.0
    for k in 1:2
        if flows[k] > 0
            inlet_rate += flows[k] * (port_energies[k] - inlet_energy)
        end
    end
    inlet_rate /= THREE_ZONE_INLET_MASS_RATIO * mass
    # 거름.
    _, overall = three_zone_coefficients(pipe, zone, max(heat_flow, 1e-12), pressure)
    filter = THREE_ZONE_FILTER_TIME_S
    liquid_motion = (lengths[1] - states[9]) / filter
    vapor_motion = (lengths[3] - states[10]) / filter
    # 벽 온도.
    wall_rates = (0.0, 0.0, 0.0)
    if three_zone_has_wall(pipe)
        floor = THREE_ZONE_WALL_FLOOR
        external = three_zone_external_coefficient(pipe)
        wall_area = three_zone_wall_area(pipe)
        capacity = pipe.wall_heat_capacity_J_K
        wall_liquid, wall_mixture, wall_vapor = walls
        net_heat = ntuple(k -> (external * wall_area * lengths[k] * (external_temperature - walls[k]) - heats[k]) /
            capacity, 3)
        liquid_rate = (net_heat[1] + max(liquid_motion, 0.0) * (wall_mixture - wall_liquid) +
            floor * (wall_mixture - wall_liquid)) / (lengths[1] + floor)
        vapor_rate = (net_heat[3] + max(vapor_motion, 0.0) * (wall_mixture - wall_vapor) +
            floor * (wall_mixture - wall_vapor)) / (lengths[3] + floor)
        mixture_gain = 0.0
        if lengths[2] > 0
            mixture_gain = max(-liquid_motion, 0.0) * (wall_liquid - wall_mixture) +
                max(-vapor_motion, 0.0) * (wall_vapor - wall_mixture)
        end
        neighbor = lengths[1] > 0 ? wall_liquid : wall_vapor
        mixture_rate = (net_heat[2] + mixture_gain + floor * (neighbor - wall_mixture)) / (lengths[2] + floor)
        wall_rates = (liquid_rate, mixture_rate, vapor_rate)
    end
    rates = (pressure_rate, inlet_rate, outlet_rate, net_flow, (heat_flow - states[5]) / filter,
        (overall[1] - states[6]) / filter, (overall[2] - states[7]) / filter, (overall[3] - states[8]) / filter,
        liquid_motion, vapor_motion, wall_rates...)
    return rates, lengths, fluid_heat, external_heat
end

@inline function state_derivatives!(dx, pipe::ThreeZonePipe2P, view, point, mode)
    internals = view.internals
    flows = (point.z[internals[1]], point.z[internals[4]])
    energy_flows = (point.z[internals[2]], point.z[internals[5]])
    port_energies = (across(point, view, 2), across(point, view, 4))
    rates, _, _, _ = three_zone_rates(pipe, three_zone_states(point, view), flows, energy_flows, port_energies,
        across(point, view, 5))
    for k in 1:13
        dx[view.states[k]] = rates[k]
    end
    return nothing
end

@inline function component_outputs!(y, pipe::ThreeZonePipe2P, view, point, mode)
    _, lengths = three_zone_state(pipe, three_zone_states(point, view))
    for k in 1:3
        y[view.outputs[k]] = lengths[k]
    end
    return nothing
end
