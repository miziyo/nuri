# 기체 관: 벽 마찰 (층류·난류 이음), 포트 막힘, 기체 압축성, 유체 관성, 벽과의 대류·전도 열전달.

# 관 포트의 막힘 압력 허용 비 (Simscape pipe.ssc의 choked_tol). 국부 조임 (0.02)과 다르다.
const GAS_PIPE_CHOKED_TOLERANCE = 0.01

"""
    PipeG(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0)

길이 L, 단면적 S, 수력 직경 D_h인 기체 관이다 (Simscape Pipe (G)와 같은 해).
포트 순서는 (A, A 에너지, B, B 에너지, 열 포트 H)다. 상태는 관 안 기체의 압력 p_I와 온도 T_I다.
V = S L, ρ_I = ρ(T_I, p_I), h_I = h(T_I)이고 ṁ_X, Φ_X는 포트 X (A, B)에서 관으로 들어가는 질량·에너지 유량이다.
- 질량: ṗ_I V ρ_I/p_I − Ṫ_I V ρ_I/T_I = ṁ_A + ṁ_B,
- 에너지: ṗ_I V (h_I/(Z R T_I) − 1) + Ṫ_I V ρ_I (c_p − h_I/T_I) + Ė_k = Φ_A + Φ_B + Q_H
  (표로 준 기체는 `gas_volume_slopes`를 쓴다).
포트 X마다 막힘을 포함한 포트 압력 p_X, 막힘 압력 p_X,ch, 단열 온도 T_XI, 관성 압력 I_X (관성이 없으면 0)가 있다.
- 단열: h(T_XI) + (ṁ_X/(S ρ_XI))²/2 = h_I + (ṁ_X/(S ρ_I))²/2, ρ_XI = ρ(T_XI, p_X),
- 운동량: p_X − p_I − I_X = δv⁺ ṁ_X/S + Δp_f(ṁ_X), δv = (1/ρ_I − 1/ρ_XI) ṁ_X/S, δv⁺ = max(δv, 0),
- 막힘: Δp_ch = p_X,ch − p_I − I_X = δv⁺ min(ṁ_X, 0)/S + Δp_f(ṁ_ch), ṁ_ch = −ρ(T_XI, p_X,ch) a(T_XI) S,
- 이음: p_X − p_I − I_X = blend(Δp_un, Δp_ch, 0.99 |Δp_ch|, |Δp_ch|, −Δp_un), Δp_un = p_node − p_I − I_X.
  절점 압력이 막힘 압력보다 낮아지면 포트 압력은 막힘 압력에 머문다.
Δp_f는 `tl_pipe_friction` (유효 길이 (L + L_add)/2, 물성 ρ_I, μ)다.
- 관성 있음 (상태 ṁ_A, ṁ_B 추가): dṁ_X/dt = (2S/L) I_X. 운동 에너지 E_k = (ṁ_A² + ṁ_B²) L/(4 S ρ_I)의
  변화율은 Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ_I − E_k (ṁ_A + ṁ_B)/(ρ_I V)다. 관성이 없으면 Ė_k = 0이다.
- 열: Q_H = Q_conv + Q_cond (`gas_pipe_heat_flow`).
각 포트의 대류는 관 쪽 전엔탈피 ht_I = h_I + (ṁ_X/(S ρ_I))²/2와 면적 S를 쓴다.
내부 미지수: 포트마다 [ṁ_X (관성이면 I_X), Φ_X, T_out,X, p_X, p_X,ch, T_XI], 마지막에 Q_H.
검사: L, S, D_h, ε, Re_lam, f_s, Nu_lam > 0, L_add ≥ 0, Re_tur > Re_lam, 시작 압력과 온도 > 0, 망에서 p0 ≥ p_min.
압축성 없는 모드는 아직 없다 (옵션 목록).
"""
struct PipeG <: Component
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
    gas::GasProperties
end

function PipeG(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0)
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
    if !dynamic_compressibility
        throw(ArgumentError("PipeG without dynamic_compressibility is not available yet"))
    end
    fluid_inertia = liquid_flag(fluid_inertia, :fluid_inertia)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    return PipeG(length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_term, laminar_reynolds,
        turbulent_reynolds, shape_factor, laminar_nusselt, fluid_inertia, initial_pressure_Pa, initial_temperature_K,
        initial_mass_flow_kg_s, DEFAULT_GAS)
end

function with_domain_parameters(component::PipeG, port_parameters)
    gas = port_parameters[1]
    if component.initial_pressure_Pa < gas.minimum_pressure_Pa
        throw(ArgumentError("PipeG initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeG(component.length_m, component.area_m2, component.hydraulic_diameter_m, component.added_length_m,
        component.roughness_term, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.laminar_nusselt, component.fluid_inertia, component.initial_pressure_Pa,
        component.initial_temperature_K, component.initial_mass_flow_kg_s, gas)
end

port_domains(::PipeG) = (GAS_TWO_PORTS..., Thermal)
port_node_suffixes(::PipeG) = (GAS_TWO_PORT_SUFFIXES..., "")
component_states(component::PipeG) = component.fluid_inertia ? 4 : 2
component_internals(::PipeG) = 13
has_state_dependent_coefficients(::PipeG) = true
is_linear(::PipeG) = false

function initial_states(component::PipeG)
    states = [component.initial_pressure_Pa, component.initial_temperature_K]
    if component.fluid_inertia
        push!(states, component.initial_mass_flow_kg_s)
        push!(states, -component.initial_mass_flow_kg_s)
    end
    return states
end

function initial_internals(component::PipeG)
    pressure_Pa = component.initial_pressure_Pa
    temperature_K = component.initial_temperature_K
    values = Float64[]
    for k in 1:2
        # [ṁ 또는 I, Φ, T_out, p_X, p_X,ch, T_XI]. 막힘 압력은 관 압력의 절반에서 시작한다.
        mass_flow_kg_s = component.fluid_inertia ? 0.0 : (k == 1 ? 1.0 : -1.0) * component.initial_mass_flow_kg_s
        append!(values, (mass_flow_kg_s, 0.0, temperature_K, pressure_Pa, pressure_Pa / 2, temperature_K))
    end
    push!(values, 0.0)
    return values
end

# 포트 k (1 = A, 2 = B)의 내부 미지수 열 6개의 첫 번호.
pipe_g_column(view, k, offset) = view.internals[6 * (k - 1) + offset]

# 포트 k의 질량 유량 [kg/s]. 관성이 있으면 상태 2 + k다.
function pipe_g_flow(component::PipeG, view, point, k)
    if component.fluid_inertia
        return state(point, view, 2 + k)
    end
    return point.z[pipe_g_column(view, k, 1)]
end

function limit_newton_step!(component::PipeG, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    for k in 1:2
        clip_newton_step!(step, pipe_g_column(view, k, 3), TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, pipe_g_column(view, k, 6), TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::PipeG, view, p, step)

Newton 갱신 z ← z − s Δz의 걸음 비율 s다. 관성이 없으면 포트 유량은 |ṁ − s Δṁ| ≤ max(2 ρ_I a_I S, 2|ṁ|)로,
포트 압력 p_X와 막힘 압력 p_X,ch는 한 걸음에 80 %까지만 줄인다 (ρ_I a_I S는 관 안 상태의 막힘 유량 크기).
정지 상태에서 시작하면 층류 마찰 기울기로 선형화한 첫 걸음이 막힘 유량의 수십 배로 튀기 때문이다.
걸음 방향과 해는 바뀌지 않는다.
"""
@inline function newton_step_scale(component::PipeG, view, p, step)
    gas = component.gas
    scale = 1.0
    pressure_Pa = state(p, view, 1)
    temperature_K = state(p, view, 2)
    choked_flow = gas_density(gas, temperature_K, pressure_Pa) * gas_sound_speed(gas, temperature_K, pressure_Pa) *
        component.area_m2
    for k in 1:2
        if !component.fluid_inertia
            column = pipe_g_column(view, k, 1)
            mass_flow = p.z[column]
            flow_step = step[column]
            flow_limit = max(2 * choked_flow, 2 * abs(mass_flow))
            next_flow = mass_flow - flow_step
            if abs(next_flow) > flow_limit
                target = next_flow > 0 ? flow_limit : -flow_limit
                scale = min(scale, (mass_flow - target) / flow_step)
            end
        end
        for offset in (4, 5)
            column = pipe_g_column(view, k, offset)
            port_pressure = p.z[column]
            pressure_step = step[column]
            if port_pressure > 0 && pressure_step > 0.8 * port_pressure
                scale = min(scale, 0.8 * port_pressure / pressure_step)
            end
        end
    end
    return scale
end

"""
    gas_pipe_friction(pipe, mass_flow, density, viscosity_Pa_s, effective_length_m)

`tl_pipe_friction`의 값과 기울기로 마찰 압력 손실 Δp [Pa]를 이중수로 만든다.
Δp는 1/ρ에 비례하므로 ∂Δp/∂ρ = −Δp/ρ다. 점성 계수는 상수다.
"""
@inline function gas_pipe_friction(pipe, mass_flow::LocalDual{N}, density::LocalDual{N}, viscosity_Pa_s,
        effective_length_m) where {N}
    loss_Pa, loss_slope = tl_pipe_friction(pipe, mass_flow.value, density.value, viscosity_Pa_s, effective_length_m)
    partials = combine_partials(loss_slope, mass_flow.partials, -loss_Pa / density.value, density.partials)
    return LocalDual{N}(loss_Pa, partials)
end

"""
    gas_pipe_heat_flow(pipe, flow_a_kg_s, flow_b_kg_s, (T_A, p_A), (T_B, p_B), wall_temperature_K, (T_I, p_I))

관 벽에서 기체로 들어가는 열유량 Q_conv + Q_cond [W]와 편미분 (∂/∂ṁ_A, ∂/∂ṁ_B, (∂/∂T_A, ∂/∂p_A), (∂/∂T_B, ∂/∂p_B),
∂/∂T_H)을 반환한다. 흐름마다의 μ, k, Pr은 들어오는 절점의 값과 관 안의 값의 평균이다. ṁ_avg = (ṁ_A − ṁ_B)/2, Re_avg = ṁ_avg D_h/(S μ_I)에서
Q_conv는 A 절점 온도로 들어오는 흐름 ṁ_avg와 B 절점 온도로 들어오는 흐름 −ṁ_avg의 `pipe_wall_convection`을
Re_avg의 −Re_lam/100 ~ Re_lam/100에서 3차 이음한 값이다. Q_cond = k_I S_H/D_h (T_H − T_I), S_H = 4 S L/D_h다.
"""
function gas_pipe_heat_flow(pipe, flow_a_kg_s, flow_b_kg_s, state_a, state_b, wall_temperature_K, state_I)
    gas = pipe.gas
    temperature_K, pressure_Pa = state_I
    viscosity_Pa_s = gas_dynamic_viscosity(gas, temperature_K, pressure_Pa)
    conductivity_W_mK = gas_conductivity(gas, temperature_K, pressure_Pa)
    prandtl = gas_prandtl(gas, temperature_K, pressure_Pa)

    # 한 방향 흐름의 (Q, ∂Q/∂ṁ, ∂Q/∂T_in, ∂Q/∂p_in, ∂Q/∂T_H). 물성도 들어오는 절점의 온도와 압력에 따라 바뀐다.
    function one_way_convection(flow_kg_s, inlet)
        inlet_temperature, inlet_pressure = seed_duals(inlet)
        inlet_viscosity = (gas_dynamic_viscosity(gas, inlet_temperature, inlet_pressure) + viscosity_Pa_s) / 2
        inlet_conductivity = (gas_conductivity(gas, inlet_temperature, inlet_pressure) + conductivity_W_mK) / 2
        inlet_prandtl = (gas_prandtl(gas, inlet_temperature, inlet_pressure) + prandtl) / 2
        heat = pipe_wall_convection(pipe, flow_kg_s, inlet[1], wall_temperature_K, dual_value(inlet_viscosity),
            dual_value(inlet_conductivity), dual_value(inlet_prandtl))
        property_heat = heat[5] * inlet_viscosity + heat[6] * inlet_conductivity + heat[7] * inlet_prandtl
        temperature_slope, pressure_slope = convert(LocalDual{2}, property_heat).partials
        return heat[1], heat[2], heat[3] + temperature_slope, pressure_slope, heat[4]
    end
    average_flow = (flow_a_kg_s - flow_b_kg_s) / 2
    forward = one_way_convection(average_flow, state_a)
    backward = one_way_convection(-average_flow, state_b)
    heat_forward = forward[1]
    heat_backward = backward[1]

    # Re_avg의 ±Re_lam/100 구간에서 Q_BA (역방향)와 Q_AB (정방향)를 잇는다.
    reynolds_flow_slope = pipe.hydraulic_diameter_m / (pipe.area_m2 * viscosity_Pa_s)
    average_reynolds = average_flow * reynolds_flow_slope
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
    conduction_factor = conductivity_W_mK * surface_area_m2 / pipe.hydraulic_diameter_m
    conduction_W = conduction_factor * (wall_temperature_K - temperature_K)

    heat_W = convection_W + conduction_W
    flow_a_slope = average_flow_slope / 2
    flow_b_slope = -average_flow_slope / 2
    state_a_slopes = (weight * forward[3], weight * forward[4])
    state_b_slopes = ((1 - weight) * backward[3], (1 - weight) * backward[4])
    wall_slope = weight * forward[5] + (1 - weight) * backward[5] + conduction_factor
    return heat_W, flow_a_slope, flow_b_slope, state_a_slopes, state_b_slopes, wall_slope
end

# 포트 X 하나의 식 6개 (운동량, 대류 에너지, 나가는 온도, 이음, 막힘, 단열)를 이중수로 조립한다.
@inline function evaluate_pipe_g_port!(residual, jacobian, component::PipeG, view, point, k)
    gas = component.gas
    area_m2 = component.area_m2
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    density_I = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy_I = gas_enthalpy(gas, temperature_K, pressure_Pa)
    viscosity_Pa_s = gas_dynamic_viscosity(gas, temperature_K, pressure_Pa)
    half_length_m = (component.length_m + component.added_length_m) / 2

    mass_port = 2k - 1
    energy_port = 2k
    rows = ntuple(j -> pipe_g_column(view, k, j), Val(6))
    columns = (port_node(view, mass_port), port_node(view, energy_port), rows...)
    values = (across(point, view, mass_port), across(point, view, energy_port), point.z[rows[1]], point.z[rows[2]],
        point.z[rows[3]], point.z[rows[4]], point.z[rows[5]], point.z[rows[6]])
    variables = seed_duals(values)
    node_pressure = variables[1]
    node_temperature = variables[2]
    energy_flow = variables[4]
    outlet_temperature = variables[5]
    port_pressure = variables[6]
    choked_pressure = variables[7]
    adiabatic_temperature = variables[8]
    # 관성이 있으면 셋째 미지수는 관성 압력 I_X이고 ṁ_X는 상태 (상수)다.
    if component.fluid_inertia
        inertia_pressure = variables[3]
        mass_flow = convert(LocalDual{8}, state(point, view, 2 + k))
    else
        inertia_pressure = convert(LocalDual{8}, 0.0)
        mass_flow = variables[3]
    end

    # 노드 보존식: ṁ_X와 Φ_X가 관으로 들어간다.
    add_flow!(residual, view, mass_port, mass_flow.value)
    add_flow!(residual, view, energy_port, energy_flow.value)
    if !component.fluid_inertia
        add_jacobian!(jacobian, port_node(view, mass_port), rows[1], 1.0)
    end
    add_jacobian!(jacobian, port_node(view, energy_port), rows[2], 1.0)

    # 단열 온도 쪽 밀도와 음속, 막힘 유량 ṁ_ch = −ρ(T_XI, p_X,ch) a(T_XI) S.
    density_X = gas_density(gas, adiabatic_temperature, port_pressure)
    choked_density = gas_density(gas, adiabatic_temperature, choked_pressure)
    sound_speed_X = gas_sound_speed(gas, adiabatic_temperature, port_pressure)
    choked_flow = -choked_density * sound_speed_X * area_m2

    # 속도 변화 δv = (1/ρ_I − 1/ρ_XI) ṁ/S와 그 양의 부분, ṁ의 음의 부분.
    velocity_change = (1 / density_I - 1 / density_X) * mass_flow / area_m2
    if velocity_change < 0
        velocity_change = zero(velocity_change)
    end
    negative_flow = mass_flow
    if negative_flow > 0
        negative_flow = zero(negative_flow)
    end
    density_I_dual = convert(LocalDual{8}, density_I)
    friction_loss = gas_pipe_friction(component, mass_flow, density_I_dual, viscosity_Pa_s, half_length_m)
    choked_loss = gas_pipe_friction(component, choked_flow, density_I_dual, viscosity_Pa_s, half_length_m)

    # 식 1 (운동량): p_X − p_I − I_X − (δv⁺ ṁ/S + Δp_f(ṁ)) = 0.
    port_drop = port_pressure - pressure_Pa - inertia_pressure
    momentum_equation = port_drop - (velocity_change * mass_flow / area_m2 + friction_loss)
    # 식 2, 3 (포트 대류): 관 쪽 전엔탈피 ht_I = h_I + (ṁ/(S ρ_I))²/2.
    inner_total_enthalpy = enthalpy_I + (mass_flow / (area_m2 * density_I))^2 / 2
    energy_equation, outlet_equation = gas_port_convection(gas, area_m2, node_pressure, node_temperature, mass_flow,
        energy_flow, outlet_temperature, inner_total_enthalpy)
    # 식 4 (이음): p_X − p_I − I_X = blend(Δp_un, Δp_ch, 0.99 |Δp_ch|, |Δp_ch|, −Δp_un).
    unchoked_drop = node_pressure - pressure_Pa - inertia_pressure
    choked_drop = choked_pressure - pressure_Pa - inertia_pressure
    choked_size = abs(choked_drop)
    blended_drop = smooth_blend(unchoked_drop, choked_drop, (1 - GAS_PIPE_CHOKED_TOLERANCE) * choked_size,
        choked_size, -unchoked_drop)
    blend_equation = port_drop - blended_drop
    # 식 5 (막힘): p_X,ch − p_I − I_X − (δv⁺ min(ṁ, 0)/S + Δp_f(ṁ_ch)) = 0.
    choked_equation = choked_drop - (velocity_change * negative_flow / area_m2 + choked_loss)
    # 식 6 (단열, c_p로 나눈 K 단위): h(T_XI) + (ṁ/(S ρ_XI))²/2 − ht_I = 0.
    adiabatic_equation = (gas_enthalpy(gas, adiabatic_temperature, port_pressure) + (mass_flow / (area_m2 * density_X))^2 / 2 -
        inner_total_enthalpy) / gas_enthalpy_scale(gas)

    stamp_dual_rows!(residual, jacobian, rows, columns,
        (momentum_equation, energy_equation, outlet_equation, blend_equation, choked_equation, adiabatic_equation))
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PipeG, view, point, mode)
    for k in 1:2
        evaluate_pipe_g_port!(residual, jacobian, component, view, point, k)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0, H에서 들어오는 열유량 Q_H.
    heat_port = 5
    heat_column = view.internals[end]
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    flow_a_kg_s = pipe_g_flow(component, view, point, 1)
    flow_b_kg_s = pipe_g_flow(component, view, point, 2)
    wall_heat_W, flow_a_slope, flow_b_slope, state_a_slopes, state_b_slopes, wall_slope = gas_pipe_heat_flow(
        component, flow_a_kg_s, flow_b_kg_s, (across(point, view, 2), across(point, view, 1)),
        (across(point, view, 4), across(point, view, 3)), across(point, view, heat_port),
        (state(point, view, 2), state(point, view, 1)))
    residual[heat_column] += heat_W - wall_heat_W
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    if !component.fluid_inertia
        add_jacobian!(jacobian, heat_column, pipe_g_column(view, 1, 1), -flow_a_slope)
        add_jacobian!(jacobian, heat_column, pipe_g_column(view, 2, 1), -flow_b_slope)
    end
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -state_a_slopes[1])
    add_jacobian!(jacobian, heat_column, port_node(view, 1), -state_a_slopes[2])
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -state_b_slopes[1])
    add_jacobian!(jacobian, heat_column, port_node(view, 3), -state_b_slopes[2])
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -wall_slope)
    return nothing
end

@inline function state_derivatives!(dx, component::PipeG, view, point, mode)
    gas = component.gas
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    flow_a_kg_s = pipe_g_flow(component, view, point, 1)
    flow_b_kg_s = pipe_g_flow(component, view, point, 2)
    energy_inflow_W = point.z[pipe_g_column(view, 1, 2)] + point.z[pipe_g_column(view, 2, 2)] +
        point.z[view.internals[end]]
    volume_m3 = component.area_m2 * component.length_m

    if component.fluid_inertia
        density_kg_m3 = gas_density(gas, temperature_K, pressure_Pa)
        inertia_a_Pa = point.z[pipe_g_column(view, 1, 1)]
        inertia_b_Pa = point.z[pipe_g_column(view, 2, 1)]
        # 관성 압력 I = (L/(2S)) dṁ/dt.
        inertance = component.length_m / (2 * component.area_m2)
        dx[view.states[3]] = inertia_a_Pa / inertance
        dx[view.states[4]] = inertia_b_Pa / inertance
        # 운동 에너지 변화율 Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ − E_k (ṁ_A + ṁ_B)/(ρ V).
        kinetic_energy_J = (flow_a_kg_s^2 + flow_b_kg_s^2) * component.length_m /
            (4 * component.area_m2 * density_kg_m3)
        kinetic_rate_W = (flow_a_kg_s * inertia_a_Pa + flow_b_kg_s * inertia_b_Pa) / density_kg_m3 -
            kinetic_energy_J * (flow_a_kg_s + flow_b_kg_s) / (density_kg_m3 * volume_m3)
        energy_inflow_W -= kinetic_rate_W
    end

    pressure_rate, temperature_rate = gas_chamber_rates(gas, volume_m3, pressure_Pa, temperature_K,
        flow_a_kg_s + flow_b_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
