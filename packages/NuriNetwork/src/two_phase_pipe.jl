# 2상 유체 관: 벽 마찰 (층류·난류 이음), 유체 관성, 벽과의 대류 열전달 (단상 Gnielinski, 2상 혼합 상관식),
# 체적실과 같은 질량·에너지 식.

"""
    Pipe2P(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66, fluid_inertia=false,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6,
        initial_mass_flow_kg_s=0, time_constant_s=0.1)

길이 L, 단면적 S, 수력 직경 D_h인 2상 유체 관이다 (Simscape Pipe (2P)와 같은 식).
포트 순서는 (A, A 에너지, B, B 에너지, 열 포트 H)다. 상태는 관 안의 압력 p_I, 내부 에너지 u_I, 연속 밀도 ρ_c이고,
관성이 있으면 ṁ_A, ṁ_B가 뒤에 온다. V = S L, m = ρ_c V, ṁ_X, Φ_X는 포트 X (A, B)에서 관으로 들어가는 질량·에너지 유량이다.
- 질량·에너지: `ConstantVolumeChamber2P`와 같다 (Σṁ = ṁ_A + ṁ_B, ΣΦ = Φ_A + Φ_B + Q_H).
- 포트 쪽 내부 에너지 u_X (운동량 플럭스용): u_X + p_X v_X − (u_I + p_I V/m) = (V/m − v_X) |V/m + v_X| (ṁ_X/S)²/2,
  v_X = v(ũ(u_X, p_X), p_X).
- 운동량: p_X − p_I − I_X = |δv| ṁ_X/S + Δp_f(ṁ_X), δv = (V/m − v_X) ṁ_X/S.
  관성이 없으면 I_X = 0이고, 있으면 dṁ_X/dt = (2S/L) I_X다.
- 마찰: Re_X = |ṁ_X| D_h/(S μ_I), μ_I = ν(ũ_I, p_I)/v_I (ν는 끝값 외삽),
  Δp_lam = ṁ (V/m) μ_I f_s L_eff/(4 D_h² S), Δp_tur = ṁ |ṁ| (V/m) f(Re_X) L_eff/(4 D_h S²), L_eff = L + L_add,
  f = Haaland (Re ≥ 1로 자름), Δp_f = blend(Δp_lam, Δp_tur, Re_lam, Re_tur, Re_X).
- 열: Q_H = h_c S_H (T_H − T_I), S_H = 4 S L/D_h (`two_phase_pipe_heat_coefficient`).
포트 대류는 관 쪽 전엔탈피 ht_I = u_I + p_I V/m + (ṁ_X L/m)²/2와 면적 S를 쓴다.
내부 미지수: 포트마다 [ṁ_X (관성이면 I_X), Φ_X, u_X], 마지막에 Q_H.
검사: L, S, D_h, ε, f_s, Nu_lam, τ, 시작 압력 > 0, L_add ≥ 0, Re_lam > 1, Re_tur > Re_lam, 건도와 기공률은 [0, 1].
"""
struct Pipe2P <: Component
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
    energy_spec::Symbol
    initial_pressure_Pa::Float64
    initial_energy_value::Float64
    initial_mass_flow_kg_s::Float64
    time_constant_s::Float64
    fluid::TwoPhaseFluid
end

function Pipe2P(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66, fluid_inertia=false,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6,
        initial_mass_flow_kg_s=0, time_constant_s=0.1)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    laminar_reynolds = liquid_parameter(laminar_reynolds, :laminar_reynolds)
    if laminar_reynolds <= 1
        throw(ArgumentError("laminar_reynolds must be greater than 1"))
    end
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    laminar_nusselt = positive_liquid_parameter(laminar_nusselt, :laminar_nusselt)
    fluid_inertia = liquid_flag(fluid_inertia, :fluid_inertia)
    energy_spec, energy_value = two_phase_initial_energy_parameter(energy_spec, initial_temperature_K,
        initial_quality, initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    time_constant_s = positive_liquid_parameter(time_constant_s, :time_constant_s)
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    return Pipe2P(length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_term, laminar_reynolds,
        turbulent_reynolds, shape_factor, laminar_nusselt, fluid_inertia, energy_spec, initial_pressure_Pa,
        energy_value, initial_mass_flow_kg_s, time_constant_s, DEFAULT_TWO_PHASE_FLUID)
end

"""
    two_phase_initial_energy_parameter(energy_spec, temperature_K, quality, void_fraction, enthalpy_J_kg,
        internal_energy_J_kg) -> (spec, value)

시작 에너지 지정 (`:temperature`, `:quality`, `:void_fraction`, `:enthalpy`, `:internal_energy`)을 검사하고
그 지정이 쓰는 값 하나를 고른다. 온도는 > 0, 건도와 기공률은 [0, 1]이다.
"""
function two_phase_initial_energy_parameter(energy_spec, temperature_K, quality, void_fraction, enthalpy_J_kg,
        internal_energy_J_kg)
    energy_spec = liquid_choice(energy_spec, :energy_spec, TWO_PHASE_INITIAL_ENERGY_SPECS)
    if energy_spec === :temperature
        return energy_spec, positive_liquid_parameter(temperature_K, :initial_temperature_K)
    end
    if energy_spec === :quality
        return energy_spec, two_phase_fraction_parameter(quality, :initial_quality)
    end
    if energy_spec === :void_fraction
        return energy_spec, two_phase_fraction_parameter(void_fraction, :initial_void_fraction)
    end
    if energy_spec === :enthalpy
        return energy_spec, liquid_parameter(enthalpy_J_kg, :initial_enthalpy_J_kg)
    end
    return energy_spec, liquid_parameter(internal_energy_J_kg, :initial_internal_energy_J_kg)
end

"""
    two_phase_initial_volume_states(fluid, initial_pressure_Pa, energy_spec, energy_value) -> [p, u, ρ_c]

관과 변환기의 시작 상태다. u(0)은 `two_phase_initial_energy`, ρ_c(0) = 1/v(ũ(u(0)), p(0))다.
"""
function two_phase_initial_volume_states(fluid::TwoPhaseFluid, initial_pressure_Pa, energy_spec, energy_value)
    energy_J_kg = two_phase_initial_energy(fluid, initial_pressure_Pa, energy_spec, energy_value)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, initial_pressure_Pa)
    density = 1 / two_phase_specific_volume(fluid, unorm, initial_pressure_Pa)
    return [initial_pressure_Pa, energy_J_kg, density]
end

function with_domain_parameters(component::Pipe2P, port_parameters)
    return Pipe2P(component.length_m, component.area_m2, component.hydraulic_diameter_m, component.added_length_m,
        component.roughness_term, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.laminar_nusselt, component.fluid_inertia, component.energy_spec, component.initial_pressure_Pa,
        component.initial_energy_value, component.initial_mass_flow_kg_s, component.time_constant_s,
        port_parameters[1])
end

port_domains(::Pipe2P) = (TWO_PHASE_TWO_PORTS..., Thermal)
port_node_suffixes(::Pipe2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "")
component_states(component::Pipe2P) = component.fluid_inertia ? 5 : 3
component_internals(::Pipe2P) = 7
has_state_dependent_coefficients(::Pipe2P) = true
is_linear(::Pipe2P) = false

function initial_states(component::Pipe2P)
    states = two_phase_initial_volume_states(component.fluid, component.initial_pressure_Pa, component.energy_spec,
        component.initial_energy_value)
    if component.fluid_inertia
        push!(states, component.initial_mass_flow_kg_s)
        push!(states, -component.initial_mass_flow_kg_s)
    end
    return states
end

function initial_internals(component::Pipe2P)
    states = initial_states(component)
    energy_J_kg = states[2]
    # [ṁ 또는 I, Φ, u_X]를 포트마다, 마지막에 Q_H.
    values = Float64[]
    for k in 1:2
        mass_flow_kg_s = component.fluid_inertia ? 0.0 : (k == 1 ? 1.0 : -1.0) * component.initial_mass_flow_kg_s
        append!(values, (mass_flow_kg_s, 0.0, energy_J_kg))
    end
    push!(values, 0.0)
    return values
end

# 포트 k (1 = A, 2 = B)의 내부 미지수 열 3개 중 offset 번째.
pipe_2p_column(view, k, offset) = view.internals[3 * (k - 1) + offset]

# 포트 k의 질량 유량 [kg/s]. 관성이 있으면 상태 3 + k다.
function pipe_2p_flow(component::Pipe2P, view, point, k)
    if component.fluid_inertia
        return state(point, view, 3 + k)
    end
    return point.z[pipe_2p_column(view, k, 1)]
end

pipe_2p_volume(component::Pipe2P) = component.area_m2 * component.length_m

function limit_newton_step!(component::Pipe2P, view, p, step)
    clip_two_phase_energy_steps!(step, view, 2)
    for k in 1:2
        clip_newton_step!(step, pipe_2p_column(view, k, 3), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    end
    return nothing
end

"""
    two_phase_haaland(reynolds, roughness_term)

Haaland 마찰 계수 f = 1/(−1.8 log₁₀(6.9/Re + (ε/(3.7 D_h))^1.11))²다.
"""
@inline function two_phase_haaland(reynolds, roughness_term)
    logarithm = log(6.9 / reynolds + roughness_term) / log(10.0)
    return 1 / (1.8 * logarithm)^2
end

"""
    two_phase_pipe_friction(pipe, mass_flow, specific_volume, viscosity)

관 포트 하나의 마찰 압력 손실 Δp_f [Pa]다 (`Pipe2P` 설명의 식). specific_volume은 V/m [m³/kg],
viscosity는 μ_I [Pa·s]다. 이중수를 받는다.
"""
@inline function two_phase_pipe_friction(pipe::Pipe2P, mass_flow, specific_volume, viscosity)
    diameter_m = pipe.hydraulic_diameter_m
    area_m2 = pipe.area_m2
    effective_length_m = pipe.length_m + pipe.added_length_m
    flow_size = abs(mass_flow)
    reynolds = flow_size * diameter_m / (area_m2 * viscosity)
    # 층류 손실 ṁ (V/m) μ f_s L_eff/(4 D_h² S).
    laminar_Pa = mass_flow * specific_volume * viscosity * pipe.shape_factor * effective_length_m /
        (4 * diameter_m^2 * area_m2)
    if reynolds <= pipe.laminar_reynolds
        return laminar_Pa
    end
    # 난류 손실 ṁ |ṁ| (V/m) f L_eff/(4 D_h S²), Re < 1이면 Re = 1로 둔다.
    clipped_reynolds = reynolds
    if clipped_reynolds < 1
        clipped_reynolds = one(reynolds)
    end
    friction_factor = two_phase_haaland(clipped_reynolds, pipe.roughness_term)
    turbulent_Pa = mass_flow * flow_size * specific_volume * friction_factor * effective_length_m /
        (4 * diameter_m * area_m2^2)
    return smooth_blend(laminar_Pa, turbulent_Pa, pipe.laminar_reynolds, pipe.turbulent_reynolds, reynolds)
end

"""
    two_phase_pipe_heat_coefficient(pipe, average_flow, pressure_Pa, unorm, specific_volume)

관 벽의 열전달 계수 h_c [W/(m²·K)]다 (Simscape `pipe.ssc`). ṁ_avg = (ṁ_A − ṁ_B)/2, 관 안 물성 (ũ_I, p_I)에서
- 단상: Re = |ṁ_avg| D_h/(S μ_I), Re₁ = max(Re, 1000), f = Haaland(Re₁),
  Nu_tur = (f/8)(Re₁ − 1000) Pr/(1 + 12.7 √(f/8) (Pr^(2/3) − 1)) (분모는 1e-6 아래로 자름), Nu = max(Nu_tur, Nu_lam),
- 2상: Re_l = |ṁ_avg| D_h/(S μ_sat,l), r = √(v_sat,v/v_sat,l), Nu_mix,tur = 0.05 (w Re_l)^0.8 Pr_sat,l^0.33
  (w = 1 (ũ < 0), r (ũ > 1), 1 − ũ + ũ r (그 사이)), Nu_mix = max(Nu_mix,tur, Nu_lam),
- 기공률 α = ũ (ũ ≤ 0 또는 ũ ≥ 1), v_v ũ/(v_l + (v_v − v_l) ũ) (그 사이),
- h_c = blend(blend(Nu k_I/D_h, Nu_mix k_sat,l/D_h, 0, Δ, α), Nu k_I/D_h, 1 − Δ, 1, ũ) (Δ는 `transition_range`).
μ, k, Pr은 끝값 외삽, v는 선형 외삽으로 읽는다. average_flow는 이중수여도 된다.
"""
@inline function two_phase_pipe_heat_coefficient(pipe::Pipe2P, average_flow, pressure_Pa, unorm, specific_volume)
    fluid = pipe.fluid
    grid = fluid.unorm
    pressures = fluid.pressures_Pa
    diameter_m = pipe.hydraulic_diameter_m
    area_m2 = pipe.area_m2
    width = fluid.transition_range

    # 관 안 물성과 포화 액체 물성.
    viscosity = two_phase_bilinear_nearest(grid, pressures, fluid.kinematic_viscosity_m2_s, unorm, pressure_Pa) /
        specific_volume
    conductivity = two_phase_bilinear_nearest(grid, pressures, fluid.conductivity_W_mK, unorm, pressure_Pa)
    prandtl = two_phase_bilinear_nearest(grid, pressures, fluid.prandtl, unorm, pressure_Pa)
    liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure_Pa)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure_Pa)
    liquid_viscosity = two_phase_bilinear_nearest(grid, pressures, fluid.kinematic_viscosity_m2_s, 0.0, pressure_Pa) /
        liquid_volume
    liquid_conductivity = two_phase_bilinear_nearest(grid, pressures, fluid.conductivity_W_mK, 0.0, pressure_Pa)
    liquid_prandtl = two_phase_bilinear_nearest(grid, pressures, fluid.prandtl, 0.0, pressure_Pa)

    # 단상 Gnielinski 상관식.
    flow_size = abs(average_flow)
    reynolds = flow_size * diameter_m / (area_m2 * viscosity)
    clipped_reynolds = reynolds
    if clipped_reynolds <= 1000
        clipped_reynolds = 1000 + zero(reynolds)
    end
    friction_factor = two_phase_haaland(clipped_reynolds, pipe.roughness_term)
    denominator = 1 + 12.7 * sqrt(friction_factor / 8) * (prandtl^(2 / 3) - 1)
    if denominator < 1e-6
        denominator = 1e-6 + zero(denominator)
    end
    turbulent_nusselt = friction_factor / 8 * (clipped_reynolds - 1000) * prandtl / denominator
    nusselt = turbulent_nusselt
    if nusselt <= pipe.laminar_nusselt
        nusselt = pipe.laminar_nusselt + zero(turbulent_nusselt)
    end

    # 2상 혼합 상관식 (포화 액체 물성).
    liquid_reynolds = flow_size * diameter_m / (area_m2 * liquid_viscosity)
    volume_ratio_root = sqrt(vapor_volume / liquid_volume)
    if unorm < 0
        weight = 1.0
    elseif unorm > 1
        weight = volume_ratio_root
    else
        weight = 1 - unorm + unorm * volume_ratio_root
    end
    mixture_turbulent_nusselt = 0.05 * (weight * liquid_reynolds)^0.8 * liquid_prandtl^0.33
    mixture_nusselt = mixture_turbulent_nusselt
    if mixture_nusselt <= pipe.laminar_nusselt
        mixture_nusselt = pipe.laminar_nusselt + zero(mixture_turbulent_nusselt)
    end

    # 기공률 (액체, 증기 쪽에서는 ũ 그대로).
    if unorm <= 0 || unorm >= 1
        void_fraction = unorm
    else
        void_fraction = vapor_volume * unorm / (liquid_volume + (vapor_volume - liquid_volume) * unorm)
    end
    single_phase = nusselt * conductivity / diameter_m
    mixture = mixture_nusselt * liquid_conductivity / diameter_m
    inner = smooth_blend(single_phase, mixture, 0.0, width, void_fraction)
    return smooth_blend(inner, single_phase, 1 - width, 1.0, unorm)
end

# 포트 X 하나의 식 3개 (운동량, 대류 에너지, 포트 쪽 내부 에너지)를 이중수로 조립한다.
@inline function evaluate_pipe_2p_port!(residual, jacobian, component::Pipe2P, view, point, k)
    fluid = component.fluid
    area_m2 = component.area_m2
    pressure_Pa = state(point, view, 1)
    energy_J_kg = state(point, view, 2)
    # V/m = 1/ρ_c [m³/kg].
    volume_per_mass = 1 / state(point, view, 3)
    unorm_I, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    specific_volume_I = two_phase_specific_volume(fluid, unorm_I, pressure_Pa)
    viscosity = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, fluid.kinematic_viscosity_m2_s, unorm_I,
        pressure_Pa) / specific_volume_I

    mass_port = 2k - 1
    energy_port = 2k
    rows = (pipe_2p_column(view, k, 1), pipe_2p_column(view, k, 2), pipe_2p_column(view, k, 3))
    columns = (port_node(view, mass_port), port_node(view, energy_port), rows...)
    values = (across(point, view, mass_port), across(point, view, energy_port), point.z[rows[1]], point.z[rows[2]],
        point.z[rows[3]])
    node_pressure, node_energy, first_unknown, energy_flow, port_energy = seed_duals(values)
    # 관성이 있으면 첫째 미지수는 관성 압력 I_X이고 ṁ_X는 상태 (상수)다.
    if component.fluid_inertia
        inertia_pressure = first_unknown
        mass_flow = convert(LocalDual{5}, state(point, view, 3 + k))
    else
        inertia_pressure = convert(LocalDual{5}, 0.0)
        mass_flow = first_unknown
    end

    # 절점 보존식: ṁ_X와 Φ_X가 관으로 들어간다.
    add_flow!(residual, view, mass_port, mass_flow.value)
    add_flow!(residual, view, energy_port, energy_flow.value)
    if !component.fluid_inertia
        add_jacobian!(jacobian, port_node(view, mass_port), rows[1], 1.0)
    end
    add_jacobian!(jacobian, port_node(view, energy_port), rows[2], 1.0)

    # 포트 쪽 비체적 v_X = v(ũ(u_X, p_X), p_X).
    unorm_X, _, _ = two_phase_normalized_energy(fluid, port_energy, node_pressure)
    specific_volume_X = two_phase_specific_volume(fluid, unorm_X, node_pressure)
    # 속도 변화 δv = (V/m − v_X) ṁ/S.
    velocity_change = (volume_per_mass - specific_volume_X) * mass_flow / area_m2
    friction_loss = two_phase_pipe_friction(component, mass_flow, volume_per_mass, viscosity)

    # 식 1 (운동량): p_X − p_I − I_X − (|δv| ṁ/S + Δp_f) = 0.
    momentum_equation = node_pressure - pressure_Pa - inertia_pressure -
        (abs(velocity_change) * mass_flow / area_m2 + friction_loss)
    # 식 2 (포트 대류): ht_I = u_I + p_I V/m + (ṁ L/m)²/2, L/m = (V/m)/S.
    inner_total_enthalpy = energy_J_kg + pressure_Pa * volume_per_mass +
        (mass_flow * volume_per_mass / area_m2)^2 / 2
    energy_equation = two_phase_port_convection(fluid, area_m2, node_pressure, node_energy, mass_flow, energy_flow,
        inner_total_enthalpy)
    # 식 3 (포트 쪽 내부 에너지): u_X + p_X v_X − h_I − (V/m − v_X) |V/m + v_X| (ṁ/S)²/2 = 0.
    inner_enthalpy = energy_J_kg + pressure_Pa * volume_per_mass
    port_equation = port_energy + node_pressure * specific_volume_X - inner_enthalpy -
        (volume_per_mass - specific_volume_X) * abs(volume_per_mass + specific_volume_X) * (mass_flow / area_m2)^2 / 2

    stamp_dual_rows!(residual, jacobian, rows, columns, (momentum_equation, energy_equation, port_equation))
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Pipe2P, view, point, mode)
    for k in 1:2
        evaluate_pipe_2p_port!(residual, jacobian, component, view, point, k)
    end

    # 열 포트: Q_H − h_c S_H (T_H − T_I) = 0, H에서 들어오는 열유량 Q_H.
    fluid = component.fluid
    heat_port = 5
    heat_column = view.internals[end]
    pressure_Pa = state(point, view, 1)
    energy_J_kg = state(point, view, 2)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    specific_volume = two_phase_specific_volume(fluid, unorm, pressure_Pa)
    temperature_K = two_phase_temperature(fluid, unorm, pressure_Pa)
    surface_area_m2 = 4 * component.area_m2 / component.hydraulic_diameter_m * component.length_m

    flow_a_column = pipe_2p_column(view, 1, 1)
    flow_b_column = pipe_2p_column(view, 2, 1)
    columns = (flow_a_column, flow_b_column, port_node(view, heat_port), heat_column)
    values = (pipe_2p_flow(component, view, point, 1), pipe_2p_flow(component, view, point, 2),
        across(point, view, heat_port), point.z[heat_column])
    flow_a, flow_b, wall_temperature, heat_W = seed_duals(values)
    average_flow = (flow_a - flow_b) / 2
    coefficient = two_phase_pipe_heat_coefficient(component, average_flow, pressure_Pa, unorm, specific_volume)
    heat_equation = heat_W - coefficient * surface_area_m2 * (wall_temperature - temperature_K)

    add_flow!(residual, view, heat_port, heat_W.value)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    if component.fluid_inertia
        # 관성이 있으면 유량은 상태다. 첫째 미지수 (I_X)에 대한 편미분은 0이다.
        heat_equation = LocalDual{4}(heat_equation.value,
            (0.0, 0.0, heat_equation.partials[3], heat_equation.partials[4]))
    end
    stamp_dual_rows!(residual, jacobian, (heat_column,), columns, (heat_equation,))
    return nothing
end

@inline function state_derivatives!(dx, component::Pipe2P, view, point, mode)
    flow_a_kg_s = pipe_2p_flow(component, view, point, 1)
    flow_b_kg_s = pipe_2p_flow(component, view, point, 2)
    energy_inflow_W = point.z[pipe_2p_column(view, 1, 2)] + point.z[pipe_2p_column(view, 2, 2)] +
        point.z[view.internals[end]]
    pressure_rate, energy_rate, density_rate = two_phase_chamber_rates(component.fluid, pipe_2p_volume(component),
        component.time_constant_s, state(point, view, 1), state(point, view, 2), state(point, view, 3),
        flow_a_kg_s + flow_b_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = energy_rate
    dx[view.states[3]] = density_rate
    if component.fluid_inertia
        # 관성 압력 I = (L/(2S)) dṁ/dt.
        inertance = component.length_m / (2 * component.area_m2)
        dx[view.states[4]] = point.z[pipe_2p_column(view, 1, 1)] / inertance
        dx[view.states[5]] = point.z[pipe_2p_column(view, 2, 1)] / inertance
    end
    return nothing
end
