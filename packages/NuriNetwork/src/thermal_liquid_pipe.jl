# 열액체 관: 벽 마찰 (층류·난류 이음), 액체 압축성, 유체 관성, 벽과의 대류·전도 열전달.

"""
    PipeTL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

길이 L, 단면적 S, 수력 직경 D_h인 관이다. 포트 순서는 (A, A 에너지, B, B 에너지, 열 포트 H)다.
상태는 관 안 액체의 압력 p_I와 온도 T_I다. ṁ_A, ṁ_B, Φ_A, Φ_B는 포트에서 관으로 들어가는 질량·에너지 유량,
Q_H는 H에서 들어오는 열유량이다. ρ, μ, u는 (T_I, p_I)의 표 값이고 V = S L, L_t = L + L_add다.
- 질량: (ṗ_I/β − Ṫ_I α) ρ V = ṁ_A + ṁ_B,
- 에너지: ṗ_I (ρ h/β − T α) V + Ṫ_I (c_p − h α) ρ V + Ė_k = Φ_A + Φ_B + Q_H,
- 관성 없음: p_A − p_I = Δp(ṁ_A, ρ, μ, L_t/2), p_B − p_I = Δp(ṁ_B, ρ, μ, L_t/2), Ė_k = 0,
- 관성 있음 (상태 ṁ_A, ṁ_B 추가): p_A − p_I = (L/(2S)) dṁ_A/dt + Δp(ṁ_A, ρ, μ, L_t/2), B도 같다.
  운동 에너지 E_k = (ṁ_A² + ṁ_B²) L/(4 S ρ)의 변화율은
  Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ − E_k (ṁ_A + ṁ_B)/(ρ V), I_A = p_A − p_I − Δp_A다.
- 열: Q_H = Q_conv + Q_cond, Q_cond = k(T_I, p_I) S_H/D_h (T_H − T_I), S_H = 4 S L/D_h는 벽 면적이다.
  Q_conv는 `pipe_wall_convection`이다.
각 포트의 대류는 관 안 내부 에너지 u_I와 길이 척도 L/2를 쓴다 (`port_conductance`).
검사: L, S, D_h, ε, Re_lam, f_s, Nu_lam > 0, L_add ≥ 0, Re_tur > Re_lam, 시작 압력과 온도 > 0, 망에서 p0 ≥ p_min.
압축성을 끄면 (`dynamic_compressibility=false`) `IncompressiblePipeTL`을 만든다. 이때 명목 압력과 온도로 밀도를
정하고, 시작 압력은 쓰지 않는다. 유체 관성은 켤 수 없다.
"""
struct PipeTL <: Component
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    added_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    laminar_nusselt::Float64
    fluid_inertia::Bool
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    initial_mass_flow_kg_s::Float64
    fluid::ThermalLiquidFluid
end

function PipeTL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    laminar_nusselt = positive_liquid_parameter(laminar_nusselt, :laminar_nusselt)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    fluid_inertia = liquid_flag(fluid_inertia, :fluid_inertia)
    if !dynamic_compressibility && fluid_inertia
        throw(ArgumentError("PipeTL fluid_inertia requires dynamic_compressibility"))
    end
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_temperature_K = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    used_pressure_Pa = dynamic_compressibility ? initial_pressure_Pa : nominal_pressure_Pa
    pipe = PipeTL(length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_term, laminar_reynolds,
        turbulent_reynolds, shape_factor, laminar_nusselt, fluid_inertia, used_pressure_Pa, initial_temperature_K,
        initial_mass_flow_kg_s, DEFAULT_THERMAL_LIQUID)
    if dynamic_compressibility
        return pipe
    end
    return IncompressiblePipeTL(pipe, nominal_pressure_Pa, nominal_temperature_K, 0.0)
end

function with_domain_parameters(component::PipeTL, port_parameters)
    fluid = port_parameters[1]
    if component.initial_pressure_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("PipeTL initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeTL(component.length_m, component.area_m2, component.hydraulic_diameter_m, component.added_length_m,
        component.roughness_term, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.laminar_nusselt, component.fluid_inertia, component.initial_pressure_Pa,
        component.initial_temperature_K, component.initial_mass_flow_kg_s, fluid)
end

port_domains(::PipeTL) = (TL_TWO_PORTS..., Thermal)
port_node_suffixes(::PipeTL) = (TL_TWO_PORT_SUFFIXES..., "")
component_states(component::PipeTL) = component.fluid_inertia ? 4 : 2
has_state_dependent_coefficients(::PipeTL) = true
is_linear(::PipeTL) = false

# 내부 미지수 순서: 관성이 없으면 [ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB, Q_H],
# 관성이 있으면 ṁ이 상태라서 [Φ_A, T_cA, Φ_B, T_cB, Q_H]다.
component_internals(component::PipeTL) = component.fluid_inertia ? 5 : 7

function initial_states(component::PipeTL)
    states = [component.initial_pressure_Pa, component.initial_temperature_K]
    if component.fluid_inertia
        push!(states, component.initial_mass_flow_kg_s)
        push!(states, -component.initial_mass_flow_kg_s)
    end
    return states
end

function initial_internals(component::PipeTL)
    temperature_K = component.initial_temperature_K
    if component.fluid_inertia
        return [0.0, temperature_K, 0.0, temperature_K, 0.0]
    end
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K, 0.0]
end

# 포트 k (1 = A, 2 = B)의 내부 미지수 열 (ṁ, Φ, T_c). ṁ이 상태이면 ṁ 열은 0이다.
function pipe_port_columns(component::PipeTL, view, k)
    columns = view.internals
    if component.fluid_inertia
        return (flow=0, energy=columns[2k - 1], temperature=columns[2k])
    end
    return (flow=columns[3k - 2], energy=columns[3k - 1], temperature=columns[3k])
end

# 포트 k (1 = A, 2 = B)의 질량 유량 [kg/s]. 관성이 있으면 상태 2 + k다.
function pipe_port_flow(component::PipeTL, view, point, k)
    if component.fluid_inertia
        return state(point, view, 2 + k)
    end
    return point.z[pipe_port_columns(component, view, k).flow]
end

function limit_newton_step!(component::PipeTL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    for k in 1:2
        clip_newton_step!(step, pipe_port_columns(component, view, k).temperature, TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    tl_pipe_friction(pipe, mass_flow_kg_s, density_kg_m3, viscosity_Pa_s, effective_length_m)

관 벽 마찰의 압력 손실 Δp [Pa]와 ∂Δp/∂ṁ를 반환한다. Re = |ṁ| D_h/(S μ),
층류 Δp_lam = ṁ μ f_s L/(2 ρ D_h² S), 난류 Δp_tur = ṁ |ṁ| f L/(2 ρ D_h S²),
f = 1/(−1.8 log₁₀(6.9/max(Re, 1) + (ε/(3.7 D_h))^1.11))² (Haaland).
Re_lam < Re < Re_tur에서는 w = 3u² − 2u³, u = (Re − Re_lam)/(Re_tur − Re_lam)로 (1 − w) Δp_lam + w Δp_tur다.
"""
function tl_pipe_friction(pipe, mass_flow_kg_s, density_kg_m3, viscosity_Pa_s, effective_length_m)
    diameter_m = pipe.hydraulic_diameter_m
    area_m2 = pipe.area_m2
    flow_size = abs(mass_flow_kg_s)
    flow_sign = mass_flow_kg_s >= 0 ? 1.0 : -1.0

    laminar_factor = viscosity_Pa_s * pipe.shape_factor * effective_length_m /
        (2 * density_kg_m3 * diameter_m^2 * area_m2)
    laminar_Pa = laminar_factor * mass_flow_kg_s
    reynolds = flow_size * diameter_m / (area_m2 * viscosity_Pa_s)
    if reynolds <= pipe.laminar_reynolds
        return laminar_Pa, laminar_factor
    end

    # Haaland 마찰 계수 f(Re)와 df/dRe. Re < 1이면 Re = 1로 둔다.
    clipped_reynolds = max(reynolds, 1.0)
    argument = 6.9 / clipped_reynolds + pipe.roughness_term
    logarithm = log10(argument)
    friction_factor = 1 / (1.8 * logarithm)^2
    friction_slope = 0.0
    if reynolds > 1
        # df/dRe = 2 · 6.9/(1.8² log₁₀(g)³ g ln 10 Re²).
        friction_slope = 2 * 6.9 / (1.8^2 * logarithm^3 * argument * log(10) * clipped_reynolds^2)
    end
    turbulent_factor = effective_length_m / (2 * density_kg_m3 * diameter_m * area_m2^2)
    squared_flow = mass_flow_kg_s * flow_size
    turbulent_Pa = squared_flow * friction_factor * turbulent_factor

    # ∂Re/∂ṁ = sign(ṁ) D_h/(S μ).
    reynolds_slope = flow_sign * diameter_m / (area_m2 * viscosity_Pa_s)
    turbulent_slope = 2 * flow_size * friction_factor * turbulent_factor +
        squared_flow * turbulent_factor * friction_slope * reynolds_slope
    if reynolds >= pipe.turbulent_reynolds
        return turbulent_Pa, turbulent_slope
    end

    # 층류와 난류 사이의 3차 이음.
    span = pipe.turbulent_reynolds - pipe.laminar_reynolds
    u = (reynolds - pipe.laminar_reynolds) / span
    weight = 3 * u^2 - 2 * u^3
    weight_slope = 6 * u * (1 - u) / span
    loss_Pa = (1 - weight) * laminar_Pa + weight * turbulent_Pa
    slope = (1 - weight) * laminar_factor + weight * turbulent_slope +
        (turbulent_Pa - laminar_Pa) * weight_slope * reynolds_slope
    return loss_Pa, slope
end

"""
    pipe_wall_convection(pipe, mass_flow_kg_s, inlet_temperature_K, wall_temperature_K, viscosity_Pa_s,
        conductivity_W_mK, prandtl)

한 방향 흐름의 벽 대류 열유량 Q [W]와 편미분 (∂Q/∂ṁ, ∂Q/∂T_in, ∂Q/∂T_w, ∂Q/∂μ, ∂Q/∂k, ∂Q/∂Pr)을 반환한다.
Re = ṁ D_h/(S μ) (부호 있음), R = max(|Re|, 1000), f = 1/(−1.8 log₁₀(6.9/R + (ε/(3.7 D_h))^1.11))²,
Nu_tur = (f/8)(R − 1000) Pr/(1 + 12.7 √(f/8)(Pr^(2/3) − 1)) (Gnielinski, 분모는 1e-6 이상),
Nu = Nu_lam, Nu_tur을 |Re|에서 Re_lam ~ Re_tur 3차 이음, NTU = Nu S_H/(|Re| S Pr) (30 이하),
Q = Re (S/D_h) Pr k (T_w − T_in)(1 − e^(−NTU))다. S_H = 4 S L/D_h다.
"""
function pipe_wall_convection(pipe, mass_flow_kg_s, inlet_temperature_K, wall_temperature_K, viscosity_Pa_s,
        conductivity_W_mK, prandtl)
    diameter_m = pipe.hydraulic_diameter_m
    area_m2 = pipe.area_m2
    surface_ratio = 4 * pipe.length_m / diameter_m
    maximum_ntu = 30.0

    reynolds = mass_flow_kg_s * diameter_m / (area_m2 * viscosity_Pa_s)
    reynolds_sign = reynolds >= 0 ? 1.0 : -1.0
    reynolds_size = abs(reynolds)
    limited_reynolds = max(reynolds_size, 1000.0)
    limit_slope = reynolds_size > 1000 ? 1.0 : 0.0

    # Haaland 마찰 계수와 df/dR.
    argument = 6.9 / limited_reynolds + pipe.roughness_term
    logarithm = log10(argument)
    friction_factor = 1 / (1.8 * logarithm)^2
    friction_slope = 2 * 6.9 / (1.8^2 * logarithm^3 * argument * log(10) * limited_reynolds^2)

    # Gnielinski 난류 Nusselt 수와 편미분 (∂/∂R, ∂/∂Pr).
    friction_root = sqrt(friction_factor / 8)
    prandtl_power = prandtl^(2 / 3)
    denominator = 1 + 12.7 * friction_root * (prandtl_power - 1)
    denominator_friction_slope = 12.7 * (prandtl_power - 1) / (16 * friction_root)
    denominator_prandtl_slope = 12.7 * friction_root * (2 / 3) * prandtl^(-1 / 3)
    if denominator < 1e-6
        denominator = 1e-6
        denominator_friction_slope = 0.0
        denominator_prandtl_slope = 0.0
    end
    numerator = friction_factor / 8 * (limited_reynolds - 1000) * prandtl
    turbulent_nusselt = numerator / denominator
    numerator_friction_slope = (limited_reynolds - 1000) * prandtl / 8
    numerator_reynolds_slope = friction_factor * prandtl / 8
    numerator_prandtl_slope = friction_factor * (limited_reynolds - 1000) / 8
    turbulent_reynolds_slope = (numerator_reynolds_slope +
        (numerator_friction_slope - turbulent_nusselt * denominator_friction_slope) * friction_slope) / denominator
    turbulent_reynolds_slope *= limit_slope
    turbulent_prandtl_slope = (numerator_prandtl_slope - turbulent_nusselt * denominator_prandtl_slope) / denominator

    # 층류와 난류 Nusselt 수의 3차 이음 (|Re| 기준).
    if reynolds_size <= pipe.laminar_reynolds
        nusselt = pipe.laminar_nusselt
        nusselt_reynolds_slope = 0.0
        nusselt_prandtl_slope = 0.0
    elseif reynolds_size >= pipe.turbulent_reynolds
        nusselt = turbulent_nusselt
        nusselt_reynolds_slope = turbulent_reynolds_slope
        nusselt_prandtl_slope = turbulent_prandtl_slope
    else
        span = pipe.turbulent_reynolds - pipe.laminar_reynolds
        u = (reynolds_size - pipe.laminar_reynolds) / span
        weight = 3 * u^2 - 2 * u^3
        weight_slope = 6 * u * (1 - u) / span
        nusselt = (1 - weight) * pipe.laminar_nusselt + weight * turbulent_nusselt
        nusselt_reynolds_slope = weight_slope * (turbulent_nusselt - pipe.laminar_nusselt) +
            weight * turbulent_reynolds_slope
        nusselt_prandtl_slope = weight * turbulent_prandtl_slope
    end

    # 전달 단위 수 NTU = Nu S_H/(|Re| S Pr), 30에서 자른다.
    if reynolds_size > nusselt * surface_ratio / (prandtl * maximum_ntu)
        ntu = nusselt * surface_ratio / (reynolds_size * prandtl)
        ntu_reynolds_slope = surface_ratio / (reynolds_size * prandtl) * nusselt_reynolds_slope - ntu / reynolds_size
        ntu_prandtl_slope = surface_ratio / (reynolds_size * prandtl) * nusselt_prandtl_slope - ntu / prandtl
    else
        ntu = maximum_ntu
        ntu_reynolds_slope = 0.0
        ntu_prandtl_slope = 0.0
    end
    effectiveness = 1 - exp(-ntu)
    effectiveness_slope = exp(-ntu)

    # Q = Re (S/D_h) Pr k (T_w − T_in) ε.
    temperature_gap = wall_temperature_K - inlet_temperature_K
    capacity = reynolds * area_m2 / diameter_m * prandtl * conductivity_W_mK
    heat_W = capacity * temperature_gap * effectiveness
    # ∂Q/∂Re (부호 있는 Re, d|Re|/dRe = sign(Re)).
    heat_reynolds_slope = area_m2 / diameter_m * prandtl * conductivity_W_mK * temperature_gap * effectiveness +
        capacity * temperature_gap * effectiveness_slope * ntu_reynolds_slope * reynolds_sign
    heat_prandtl_slope = reynolds * area_m2 / diameter_m * conductivity_W_mK * temperature_gap * effectiveness +
        capacity * temperature_gap * effectiveness_slope * ntu_prandtl_slope
    heat_conductivity_slope = reynolds * area_m2 / diameter_m * prandtl * temperature_gap * effectiveness
    heat_wall_slope = capacity * effectiveness
    # ∂Re/∂ṁ = D_h/(S μ), ∂Re/∂μ = −Re/μ.
    heat_flow_slope = heat_reynolds_slope * diameter_m / (area_m2 * viscosity_Pa_s)
    heat_viscosity_slope = -heat_reynolds_slope * reynolds / viscosity_Pa_s
    return heat_W, heat_flow_slope, -heat_wall_slope, heat_wall_slope, heat_viscosity_slope,
        heat_conductivity_slope, heat_prandtl_slope
end

"""
    pipe_inlet_convection(pipe, mass_flow_kg_s, inlet_temperature_K, wall_temperature_K, pressure_Pa, volume_properties)

포트 쪽 입구 온도 T_in으로 들어오는 흐름의 Q (`pipe_wall_convection`)를 구한다. 물성은 입구 값 (T_in, p_I)과
관 안 값의 평균이다: μ = (μ(T_in, p_I) + μ_I)/2, k, Pr도 같다.
반환값은 (Q, ∂Q/∂ṁ, ∂Q/∂T_in, ∂Q/∂T_w)다. ∂Q/∂T_in은 입구 물성의 T 편미분을 포함한다.
"""
function pipe_inlet_convection(pipe, mass_flow_kg_s, inlet_temperature_K, wall_temperature_K, pressure_Pa,
        volume_properties)
    fluid = pipe.fluid
    inlet_viscosity = tl_dynamic_viscosity(fluid, inlet_temperature_K, pressure_Pa)
    inlet_conductivity = tl_conductivity(fluid, inlet_temperature_K, pressure_Pa)
    inlet_prandtl = tl_prandtl(fluid, inlet_temperature_K, pressure_Pa)
    viscosity_Pa_s = (inlet_viscosity.value + volume_properties.viscosity) / 2
    conductivity_W_mK = (inlet_conductivity.value + volume_properties.conductivity) / 2
    prandtl = (inlet_prandtl.value + volume_properties.prandtl) / 2
    heat_W, flow_slope, inlet_slope, wall_slope, viscosity_slope, conductivity_slope, prandtl_slope =
        pipe_wall_convection(pipe, mass_flow_kg_s, inlet_temperature_K, wall_temperature_K, viscosity_Pa_s,
            conductivity_W_mK, prandtl)
    # 평균 물성의 T_in 편미분은 입구 물성 편미분의 절반이다.
    inlet_slope += (viscosity_slope * inlet_viscosity.slope_T + conductivity_slope * inlet_conductivity.slope_T +
        prandtl_slope * inlet_prandtl.slope_T) / 2
    return heat_W, flow_slope, inlet_slope, wall_slope
end

"""
    pipe_heat_flow(pipe, flow_a_kg_s, flow_b_kg_s, temperature_a_K, temperature_b_K, wall_temperature_K,
        pressure_Pa, temperature_K)

관 벽에서 액체로 들어가는 열유량 Q_conv + Q_cond [W]와 편미분 (∂/∂ṁ_A, ∂/∂ṁ_B, ∂/∂T_A, ∂/∂T_B, ∂/∂T_H)을 반환한다.
ṁ_avg = (ṁ_A − ṁ_B)/2, Re_avg = ṁ_avg D_h/(S μ_I)에서
Q_conv = Q_BA, Q_AB를 Re_avg의 −Re_lam/100 ~ Re_lam/100에서 3차 이음한 값이다.
Q_AB는 A 온도로 들어오는 흐름 ṁ_avg, Q_BA는 B 온도로 들어오는 흐름 −ṁ_avg의 `pipe_inlet_convection`이다.
Q_cond = k_I S_H/D_h (T_H − T_I)다.
"""
function pipe_heat_flow(pipe, flow_a_kg_s, flow_b_kg_s, temperature_a_K, temperature_b_K, wall_temperature_K,
        pressure_Pa, temperature_K)
    fluid = pipe.fluid
    volume_viscosity = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    volume_conductivity = tl_conductivity(fluid, temperature_K, pressure_Pa).value
    volume_prandtl = tl_prandtl(fluid, temperature_K, pressure_Pa).value
    volume_properties = (viscosity=volume_viscosity, conductivity=volume_conductivity, prandtl=volume_prandtl)

    average_flow = (flow_a_kg_s - flow_b_kg_s) / 2
    forward = pipe_inlet_convection(pipe, average_flow, temperature_a_K, wall_temperature_K, pressure_Pa,
        volume_properties)
    backward = pipe_inlet_convection(pipe, -average_flow, temperature_b_K, wall_temperature_K, pressure_Pa,
        volume_properties)
    heat_forward = forward[1]
    heat_backward = backward[1]

    # Re_avg의 ±Re_lam/100 구간에서 Q_BA (역방향)와 Q_AB (정방향)를 잇는다.
    average_reynolds = average_flow * pipe.hydraulic_diameter_m / (pipe.area_m2 * volume_viscosity)
    reynolds_flow_slope = pipe.hydraulic_diameter_m / (pipe.area_m2 * volume_viscosity)
    blend_limit = pipe.laminar_reynolds / 100
    if average_reynolds <= -blend_limit
        weight = 0.0
        weight_slope = 0.0
    elseif average_reynolds >= blend_limit
        weight = 1.0
        weight_slope = 0.0
    else
        u = (average_reynolds + blend_limit) / (2 * blend_limit)
        weight = 3 * u^2 - 2 * u^3
        weight_slope = 6 * u * (1 - u) / (2 * blend_limit)
    end
    convection_W = (1 - weight) * heat_backward + weight * heat_forward
    # Q_BA는 −ṁ_avg를 받으므로 ṁ_avg 편미분의 부호가 바뀐다.
    average_flow_slope = (1 - weight) * (-backward[2]) + weight * forward[2] +
        (heat_forward - heat_backward) * weight_slope * reynolds_flow_slope

    surface_area_m2 = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
    conduction_factor = volume_conductivity * surface_area_m2 / pipe.hydraulic_diameter_m
    conduction_W = conduction_factor * (wall_temperature_K - temperature_K)

    heat_W = convection_W + conduction_W
    flow_a_slope = average_flow_slope / 2
    flow_b_slope = -average_flow_slope / 2
    temperature_a_slope = weight * forward[3]
    temperature_b_slope = (1 - weight) * backward[3]
    wall_slope = weight * forward[4] + (1 - weight) * backward[4] + conduction_factor
    return heat_W, flow_a_slope, flow_b_slope, temperature_a_slope, temperature_b_slope, wall_slope
end

@inline function evaluate!(residual, jacobian, component::PipeTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    half_length_m = (component.length_m + component.added_length_m) / 2
    conductance = port_conductance(fluid, component.area_m2, component.length_m / 2)

    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        columns = pipe_port_columns(component, view, k)
        mass_flow_kg_s = pipe_port_flow(component, view, point, k)
        energy_flow_W = point.z[columns.energy]

        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), columns.flow, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), columns.energy, 1.0)

        # 관성이 없으면 포트 압력 식 p_port − p_I − Δp(ṁ) = 0을 ṁ 열의 행에 둔다.
        if !component.fluid_inertia
            loss_Pa, loss_slope = tl_pipe_friction(component, mass_flow_kg_s, density_kg_m3, viscosity_Pa_s,
                half_length_m)
            residual[columns.flow] += across(point, view, mass_port) - pressure_Pa - loss_Pa
            add_jacobian!(jacobian, columns.flow, port_node(view, mass_port), 1.0)
            add_jacobian!(jacobian, columns.flow, columns.flow, -loss_slope)
        end

        convection = ConvectionColumns(columns.flow, columns.energy, columns.temperature, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0,
            mass_flow_kg_s, energy_flow_W, point.z[columns.temperature], inner_energy_J_kg, columns.energy,
            columns.temperature, mass_port, energy_port)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0, H에서 들어오는 열유량 Q_H.
    heat_port = 5
    heat_column = view.internals[end]
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    flow_a_kg_s = pipe_port_flow(component, view, point, 1)
    flow_b_kg_s = pipe_port_flow(component, view, point, 2)
    wall_heat_W, flow_a_slope, flow_b_slope, temperature_a_slope, temperature_b_slope, wall_slope = pipe_heat_flow(
        component, flow_a_kg_s, flow_b_kg_s, across(point, view, 2), across(point, view, 4),
        across(point, view, heat_port), pressure_Pa, temperature_K)
    residual[heat_column] += heat_W - wall_heat_W
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, pipe_port_columns(component, view, 1).flow, -flow_a_slope)
    add_jacobian!(jacobian, heat_column, pipe_port_columns(component, view, 2).flow, -flow_b_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -temperature_a_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -temperature_b_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -wall_slope)
    return nothing
end

@inline function state_derivatives!(dx, component::PipeTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    flow_a_kg_s = pipe_port_flow(component, view, point, 1)
    flow_b_kg_s = pipe_port_flow(component, view, point, 2)
    energy_inflow_W = point.z[pipe_port_columns(component, view, 1).energy] +
        point.z[pipe_port_columns(component, view, 2).energy] + point.z[view.internals[end]]
    volume_m3 = component.area_m2 * component.length_m

    if component.fluid_inertia
        density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
        viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
        half_length_m = (component.length_m + component.added_length_m) / 2
        loss_a_Pa = tl_pipe_friction(component, flow_a_kg_s, density_kg_m3, viscosity_Pa_s, half_length_m)[1]
        loss_b_Pa = tl_pipe_friction(component, flow_b_kg_s, density_kg_m3, viscosity_Pa_s, half_length_m)[1]
        # 관성 압력 I = p_port − p_I − Δp = (L/(2S)) dṁ/dt.
        inertia_a_Pa = across(point, view, 1) - pressure_Pa - loss_a_Pa
        inertia_b_Pa = across(point, view, 3) - pressure_Pa - loss_b_Pa
        inertance = component.length_m / (2 * component.area_m2)
        dx[view.states[3]] = inertia_a_Pa / inertance
        dx[view.states[4]] = inertia_b_Pa / inertance
        # 운동 에너지 변화율 Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ − E_k (ṁ_A + ṁ_B)/(ρ V).
        kinetic_energy_J = (flow_a_kg_s^2 + flow_b_kg_s^2) * component.length_m / (4 * component.area_m2 * density_kg_m3)
        kinetic_rate_W = (flow_a_kg_s * inertia_a_Pa + flow_b_kg_s * inertia_b_Pa) / density_kg_m3 -
            kinetic_energy_J * (flow_a_kg_s + flow_b_kg_s) / (density_kg_m3 * volume_m3)
        energy_inflow_W -= kinetic_rate_W
    end

    pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K,
        flow_a_kg_s + flow_b_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
