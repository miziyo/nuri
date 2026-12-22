# 512a. 수평 3구역 관의 상별 열전달과 두 보존 포트를 연결한다.
"""
    ThreeZonePipe2P(; external_coefficient_W_m2K=100, internal_fin_ratio=0,
        external_fin_ratio=0, internal_fin_efficiency=0.5, external_fin_efficiency=0.5, ...)

열용량 없는 벽을 가진 수평 2상 유체 관이다. 포트는 A, B, H 순이며 출력은 액체·혼합물·증기의
길이 비율이다. 혼합물과 증기가 공존하면 엔탈피 구간과 유효도를 맞추어 전열면을 나눈다.
단상은 Q = ṁ cp (T_H − T_in) (1 − exp(−UA/(ṁ cp + k_v S/D))), 혼합물은 Q = UA (T_H − T_sat)다.
정체 열전도 S_w (T_H − T_out) / (D/k_v + 1/h_ext)를 더한다. k_v는 포화 증기 열전도도다.
면적은 m², 길이는 m, 온도는 K, 압력은 Pa, 열유량은 W 단위다.
압력, 출구 내부 에너지, 연속 밀도, 입구 내부 에너지, 혼합물·증기 구역의 전열계수 비를 적분한다.
전열계수 비는 τ dr/dt = UA/UA₀ − r, τ = 1 s로 완화한다. UA₀는 현재 유량에서 계산한 초기
상태의 전열계수다. 임계압력 미만에서 쓰며 액체가 포함된 다구역 분배는 준정상으로 계산한다.
"""
struct ThreeZonePipe2P <: Component
    pipe::Pipe2P
    outside_W_m2K::Float64
    inside_factor::Float64
end

function ThreeZonePipe2P(; external_coefficient_W_m2K=100, internal_fin_ratio=0, external_fin_ratio=0,
        internal_fin_efficiency=0.5, external_fin_efficiency=0.5, length_m=5, area_m2=0.01,
        hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66, energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6, initial_internal_energy_J_kg=1.5e6)
    outside = positive_liquid_parameter(external_coefficient_W_m2K, :external_coefficient_W_m2K)
    inside_ratio = liquid_parameter(internal_fin_ratio, :internal_fin_ratio)
    outside_ratio = liquid_parameter(external_fin_ratio, :external_fin_ratio)
    if inside_ratio < 0 || outside_ratio < 0
        throw(ArgumentError("핀 면적비는 음수가 될 수 없다"))
    end
    inside_eff = two_phase_fraction_parameter(internal_fin_efficiency, :internal_fin_efficiency)
    outside_eff = two_phase_fraction_parameter(external_fin_efficiency, :external_fin_efficiency)
    pipe = Pipe2P(; length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_m, laminar_reynolds,
        turbulent_reynolds, shape_factor, laminar_nusselt, energy_spec, initial_pressure_Pa, initial_temperature_K,
        initial_quality, initial_void_fraction, initial_enthalpy_J_kg, initial_internal_energy_J_kg)
    return ThreeZonePipe2P(pipe, outside * (1 + outside_ratio * outside_eff), 1 + inside_ratio * inside_eff)
end

function with_domain_parameters(component::ThreeZonePipe2P, parameters)
    pipe = with_domain_parameters(component.pipe, parameters)
    return ThreeZonePipe2P(pipe, component.outside_W_m2K, component.inside_factor)
end

port_domains(component::ThreeZonePipe2P) = port_domains(component.pipe)
port_node_suffixes(component::ThreeZonePipe2P) = port_node_suffixes(component.pipe)
component_internals(::ThreeZonePipe2P) = 7
component_states(::ThreeZonePipe2P) = 6
component_outputs(::ThreeZonePipe2P) = 3
function initial_states(component::ThreeZonePipe2P)
    states = initial_states(component.pipe)
    normalized = first(two_phase_normalized_energy(component.pipe.fluid, states[2], states[1]))
    if 0 < normalized < 1
        # 혼합 구역의 시작 체적도 아래 로그 평균의 영 구간 극한으로 초기화한다.
        states[3] *= log1p(1e-6) / 1e-6
    end
    push!(states, states[2])
    push!(states, 1.0)
    push!(states, 1.0)
    return states
end
initial_internals(component::ThreeZonePipe2P) = initial_internals(component.pipe)
has_state_dependent_coefficients(::ThreeZonePipe2P) = true
is_linear(::ThreeZonePipe2P) = false

function limit_newton_step!(component::ThreeZonePipe2P, view, point, step)
    return limit_newton_step!(component.pipe, view, point, step)
end

# 포화 액체와 증기 사이에서 건도에 따른 Cavallini-Zecchin 계수의 적분 평균을 구한다.
# 적분 구간이 작으면 중점 규칙으로 차분 소거를 피한다.
function zone_quality_factor(volume_ratio, quality_in, quality_out)
    slope = sqrt(volume_ratio) - 1
    start = 1 + slope * quality_in
    span = slope * (quality_out - quality_in)
    if abs(span) < 1e-6
        return (start + span / 2)^0.8
    end
    return start^1.8 * expm1(1.8 * log1p(span / start)) / (1.8 * span)
end

function zone_viscosity(fluid, normalized, pressure)
    rows = fluid.unorm
    cols = fluid.pressures_Pa
    energy = two_phase_clamp(normalized, first(rows), last(rows))
    pressure = two_phase_clamp(pressure, first(cols), last(cols))
    i = moist_air_segment(rows, energy)
    index = moist_air_segment(cols, pressure)
    wx = (energy - rows[i]) / (rows[i+1] - rows[i])
    wy = (pressure - cols[index]) / (cols[index+1] - cols[index])
    viscosity(row, col) = fluid.kinematic_viscosity_m2_s[row, col] / fluid.specific_volume_m3_kg[row, col]
    lower = (1 - wx) * viscosity(i, index) + wx * viscosity(i+1, index)
    upper = (1 - wx) * viscosity(i, index+1) + wx * viscosity(i+1, index+1)
    return (1 - wy) * lower + wy * upper
end

# 구역 대표 상태에서 동점성계수와 Pr = cp μ / k로 점도와 정압 비열을 복원한다.
function zone_properties(pipe, pressure, normalized, rate)
    fluid = pipe.fluid
    read_property(table) = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, table, normalized, pressure)
    # 점도는 격자점에서 μ = ν/v로 만든 뒤 보간한다. 두 표를 따로 보간하면 Pr에서 구한 비열도 바뀐다.
    viscosity = zone_viscosity(fluid, normalized, pressure)
    conductivity = read_property(fluid.conductivity_W_mK)
    prandtl = read_property(fluid.prandtl)
    cp = prandtl * conductivity / viscosity
    reynolds = rate * pipe.hydraulic_diameter_m / (pipe.area_m2 * viscosity)
    return (; conductivity, prandtl, cp, reynolds)
end

# 전체 관을 해당 구역이 차지할 때의 양측 열전도도 합성값 UA [W/K].
function zone_conductance(component, properties, nusselt)
    pipe = component.pipe
    diameter = pipe.hydraulic_diameter_m
    surface = 4 * pipe.length_m * pipe.area_m2 / diameter
    inner = component.inside_factor * max(pipe.laminar_nusselt, nusselt) * properties.conductivity / diameter
    return surface / (1 / inner + 1 / component.outside_W_m2K)
end

function zone_sensible(component, pressure, normalized, rate)
    props = zone_properties(component.pipe, pressure, normalized, rate)
    reynolds = max(1000.0, props.reynolds)
    friction = two_phase_haaland(reynolds, component.pipe.roughness_term) / 8
    denominator = 1 + 12.7 * sqrt(friction) * (props.prandtl^(2/3) - 1)
    nusselt = friction * (reynolds - 1000) * props.prandtl / max(denominator, 1e-6)
    return zone_conductance(component, props, nusselt), rate * props.cp
end

# 입구에서부터 액체 → 혼합물 → 증기 순서로 계산한다. 냉각일 때는 이 순서가 뒤집힌다.
function zone_transfer(component, pressure, outlet_energy, inlet_energy, rate, ambient)
    pipe = component.pipe
    fluid = pipe.fluid
    if pressure >= fluid.critical_pressure_Pa
        throw(DomainError(pressure, "3구역 관은 임계압력 미만이어야 한다"))
    end
    inlet, sat_liquid, sat_vapor = two_phase_normalized_energy(fluid, inlet_energy, pressure)
    outlet, _, _ = two_phase_normalized_energy(fluid, outlet_energy, pressure)
    saturation = two_phase_temperature(fluid, 0.0, pressure)
    temperature = two_phase_temperature(fluid, inlet, pressure)
    heating = ambient >= saturation
    before = zero(rate)
    remaining = one(rate)
    # 정체 시 열전도는 포화 증기 전도도와 관경으로 정한다. 512a의 R2026a 정체 실험 참조.
    conductivity = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, fluid.conductivity_W_mK,
        1.0, pressure)
    diameter = pipe.hydraulic_diameter_m
    surface = 4 * pipe.length_m * pipe.area_m2 / diameter
    stagnant = surface / (diameter / conductivity + 1 / component.outside_W_m2K)
    floor_capacity = conductivity * pipe.area_m2 / diameter
    heat = stagnant * (ambient - two_phase_temperature(fluid, outlet, pressure))
    if inlet < 0 || inlet > 1
        # 단상의 온도 변화가 포화점에 닿으면 그 길이를 역산한다.
        liquid = inlet < 0
        same_side = liquid ? min(outlet, 0.0) : max(outlet, 1.0)
        conductance, capacity = zone_sensible(component, pressure, (inlet + same_side) / 2, rate)
        if rate <= 0
            return heat, liquid ? (1.0, 0.0, 0.0) : (0.0, 0.0, 1.0)
        end
        approach = ambient - temperature
        effectiveness = -expm1(-conductance / (capacity + floor_capacity))
        if (liquid && outlet < 0) || (!liquid && outlet > 1) || heating != liquid || abs(approach * effectiveness) <= abs(saturation - temperature)
            heat += capacity * approach * effectiveness
            return heat, liquid ? (1.0, 0.0, 0.0) : (0.0, 0.0, 1.0)
        end
        before = -(capacity + floor_capacity) * log1p(-(saturation - temperature) / approach) / conductance
        heat += capacity * (saturation - temperature)
        remaining -= before
    end

    # 2상 구간에서 포화 엔탈피 차를 모두 채우면 나머지 면적으로 반대쪽 단상을 계산한다.
    volume_liquid = two_phase_specific_volume(fluid, 0.0, pressure)
    volume_vapor = two_phase_specific_volume(fluid, 1.0, pressure)
    latent = sat_vapor - sat_liquid + pressure * (volume_vapor - volume_liquid)
    quality = two_phase_clamp(inlet, 0.0, 1.0)
    quality_out = two_phase_clamp(outlet, 0.0, 1.0)
    liquid_props = zone_properties(pipe, pressure, 0.0, rate)
    # 포트 건도가 같을 때 R2026a에서 관측한 미소 구간을 쓴다. 512a의 상 변화 실험 참조.
    if abs(quality_out - quality) < 1e-6
        quality_out = quality + 1e-6
    end
    factor = zone_quality_factor(volume_vapor / volume_liquid, quality, quality_out)
    nusselt = zero(rate)
    if rate > 0
        nusselt = 0.05 * liquid_props.reynolds^0.8 * liquid_props.prandtl^0.33 * factor
    end
    mixed_power = zone_conductance(component, liquid_props, nusselt) * (ambient - saturation)
    mixed = remaining
    after = zero(rate)
    needed = rate * latent * (heating ? 1 - quality : -quality)
    if (outlet < 0 || outlet > 1) && rate > 0 && abs(mixed_power * remaining) > abs(needed)
        mixed = needed / mixed_power
        after = remaining - mixed
        terminal = heating ? max(outlet, 1.0) : min(outlet, 0.0)
        normalized = heating ? (1 + terminal) / 2 : terminal / 2
        conductance, capacity = zone_sensible(component, pressure, normalized, rate)
        heat += capacity * (ambient - saturation) * (-expm1(-after * conductance / (capacity + floor_capacity)))
    end
    heat += mixed_power * mixed
    return heat, heating ? (before, mixed, after) : (after, mixed, before)
end

# 혼합물과 증기가 공존할 때 증기 구역의 열교환기 유효도와 엔탈피 차를 맞춘다.
# 가열은 1-exp(-NTU·z), 냉각은 exp(NTU·z)-1을 (1-z)·target과 같게 놓는다.
# 냉각은 로그 형태로 바꾸어 작은 유량에서도 지수가 넘치지 않게 한다.
function zone_vapor_length(ntu, target, cooling)
    fraction = target / (ntu + target)
    for i in 1:24
        if cooling
            remaining = target * (1 - fraction)
            residual = ntu * fraction - log1p(remaining)
            slope = ntu + target / (1 + remaining)
        else
            residual = -expm1(-ntu * fraction) - target * (1 - fraction)
            slope = ntu * exp(-ntu * fraction) + target
        end
        step = residual / slope
        fraction -= step
        if i > 1 && abs(step) < 1e-14
            break
        end
    end
    return fraction
end

# 현재 온도·압력에서 혼합물·증기 구역이 각각 전장을 차지할 때의 UA [W/K].
function boundary_conductances(component, pressure, inlet, outlet, rate)
    pipe = component.pipe
    fluid = pipe.fluid
    liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure)
    start = two_phase_clamp(inlet, 0.0, 1.0)
    finish = two_phase_clamp(outlet, 0.0, 1.0)
    if abs(finish - start) < 1e-6
        finish = start + 1e-6
    end
    liquid_props = zone_properties(pipe, pressure, 0.0, rate)
    quality = zone_quality_factor(vapor_volume / liquid_volume, start, finish)
    nusselt = zero(rate)
    if rate > 0
        nusselt = 0.05 * liquid_props.reynolds^0.8 * liquid_props.prandtl^0.33 * quality
    end
    mixed = zone_conductance(component, liquid_props, nusselt)
    midpoint = (max(1.0, inlet) + max(1.0, outlet)) / 2
    vapor, capacity = zone_sensible(component, pressure, midpoint, rate)
    return mixed, vapor, capacity, liquid_props.cp
end

# 초기 관의 입출구 상태가 같을 때를 기준으로 잡는다. 초기 유량은 네트워크가 정한다.
function reference_conductances(component, rate)
    pipe = component.pipe
    pressure = pipe.initial_pressure_Pa
    energy = two_phase_initial_energy(pipe.fluid, pressure, pipe.energy_spec, pipe.initial_energy_value)
    normalized = first(two_phase_normalized_energy(pipe.fluid, energy, pressure))
    mixed, vapor, _, _ = boundary_conductances(component, pressure, normalized, normalized, rate)
    return mixed, vapor
end

function moving_vapor(component, pressure, inlet, outlet, rate, ambient, mixed_ratio, vapor_ratio)
    pipe = component.pipe
    fluid = pipe.fluid
    diameter = pipe.hydraulic_diameter_m
    surface = 4 * pipe.length_m * pipe.area_m2 / diameter
    saturation = two_phase_temperature(fluid, 1.0, pressure)
    outlet_temperature = two_phase_temperature(fluid, outlet, pressure)
    inlet_temperature = two_phase_temperature(fluid, inlet, pressure)
    conductivity = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa,
        fluid.conductivity_W_mK, 1.0, pressure)
    floor_capacity = conductivity * pipe.area_m2 / diameter
    stagnant = surface / (diameter / conductivity + 1 / component.outside_W_m2K)
    heat = stagnant * (ambient - outlet_temperature)
    low = min(inlet, outlet)
    high = max(inlet, outlet)
    liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure)
    terminal_volume = two_phase_specific_volume(fluid, high, pressure)
    liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, pressure)
    terminal_energy = two_phase_energy_from_unorm(fluid, high, pressure)
    latent = vapor_energy - liquid_energy + pressure * (vapor_volume - liquid_volume)
    sensible = terminal_energy - vapor_energy + pressure * (terminal_volume - vapor_volume)

    mixed_conductance, vapor_conductance, capacity, liquid_cp =
        boundary_conductances(component, pressure, inlet, outlet, rate)
    # 분율에는 지연된 전열계수를, 실제 열유량에는 현재 전열계수를 사용한다.
    initial_mixed, initial_vapor = reference_conductances(component, rate)
    effective_ntu = initial_vapor * vapor_ratio / (capacity + floor_capacity)
    vapor_cp = capacity / rate
    effective_capacity = capacity + floor_capacity * vapor_cp / liquid_cp
    target = initial_mixed * mixed_ratio * sensible / (effective_capacity * latent * (1 - low))
    fraction = zone_vapor_length(effective_ntu, target, inlet > 1)
    ntu = vapor_conductance / (capacity + floor_capacity)
    heat += (1 - fraction) * mixed_conductance * (ambient - saturation)
    heat -= capacity * expm1(-ntu * fraction) * (ambient - max(inlet_temperature, saturation))
    return heat, (zero(fraction), 1 - fraction, fraction)
end

function zone_network_transfer(component, view, point, flow_a, flow_b, ambient)
    pressure = state(point, view, 1)
    outlet = state(point, view, 2)
    inlet = state(point, view, 4)
    rate = max(flow_a, flow_b, zero(flow_a))
    fluid = component.pipe.fluid
    norm_in = first(two_phase_normalized_energy(fluid, inlet, pressure))
    norm_out = first(two_phase_normalized_energy(fluid, outlet, pressure))
    if pressure >= fluid.critical_pressure_Pa
        throw(DomainError(pressure, "3구역 관은 임계압력 미만이어야 한다"))
    end
    if rate > 0 && 0 < min(norm_in, norm_out) < 1 && max(norm_in, norm_out) > 1
        return moving_vapor(component, pressure, norm_in, norm_out, rate, ambient,
            state(point, view, 5), state(point, view, 6))
    end
    return zone_transfer(component, pressure, outlet, inlet, rate, ambient)
end

# 건도에 비례해 비체적 v가 달라지는 구역에서 ρ = 1/v를 적분한다.
# v_out/v_in ≈ 1 부근의 분모와 분자를 같은 미소 구간에서 계산한다.
function zone_mixture(fluid, pressure, start, finish)
    vl = two_phase_specific_volume(fluid, 0.0, pressure)
    vv = two_phase_specific_volume(fluid, 1.0, pressure)
    low = vl + min(start, finish) * (vv - vl)
    change = max(abs(finish - start) * (vv - vl) / low, 1e-6)
    density = log1p(change) / (low * change)
    liquid = (density - 1 / vv) / (1 / vl - 1 / vv)
    return density, liquid
end

function evaluate_zone_port!(residual, jacobian, component, view, point, k)
    pipe = component.pipe
    fluid = pipe.fluid
    pressure = state(point, view, 1)
    outlet = state(point, view, 2)
    inlet = state(point, view, 4)
    volume = 1 / state(point, view, 3)
    outlet_normalized = first(two_phase_normalized_energy(fluid, outlet, pressure))
    inlet_normalized = first(two_phase_normalized_energy(fluid, inlet, pressure))
    outlet_volume = two_phase_specific_volume(fluid, outlet_normalized, pressure)
    mass_port = 2k - 1
    energy_port = 2k
    rows = (pipe_2p_column(view, k, 1), pipe_2p_column(view, k, 2), pipe_2p_column(view, k, 3))
    other = pipe_2p_column(view, 3 - k, 1)
    columns = (port_node(view, mass_port), port_node(view, energy_port), rows..., other)
    values = (across(point, view, mass_port), across(point, view, energy_port),
        point.z[rows[1]], point.z[rows[2]], point.z[rows[3]], point.z[other])
    node_pressure, node_energy, flow, power, port_energy, opposite_flow = seed_duals(values)
    # 운동량 플럭스의 단열 투영은 구역 평균 상태에서 시작한다. 에너지 수송은 출구 상태를 쓴다.
    middle = (inlet + outlet) / 2
    mean_normalized = first(two_phase_normalized_energy(fluid, middle, pressure))
    mean_volume = two_phase_specific_volume(fluid, mean_normalized, pressure)
    viscosity = (zone_viscosity(fluid, inlet_normalized, pressure) +
        zone_viscosity(fluid, outlet_normalized, pressure)) / 2
    if 0 < min(outlet_normalized, inlet_normalized) < 1 && max(outlet_normalized, inlet_normalized) > 1
        _, liquid = zone_mixture(fluid, pressure, min(outlet_normalized, inlet_normalized), 1.0)
        mixed_mu = liquid * zone_viscosity(fluid, 0.0, pressure) +
            (1 - liquid) * zone_viscosity(fluid, 1.0, pressure)
        vapor_mu = (zone_viscosity(fluid, 1.0, pressure) +
            zone_viscosity(fluid, max(outlet_normalized, inlet_normalized), pressure)) / 2
        _, fractions = zone_network_transfer(component, view, point,
            flow, opposite_flow, across(point, view, 5))
        viscosity = fractions[2] * mixed_mu + fractions[3] * vapor_mu

        # 두 구역은 포화 증기 경계를 공유한다. 양 끝의 h = u + pv를 구역별로
        # 평균한 후 길이 비율로 가중한다. 운동에너지의 비체적에도 같은 평균을 쓴다.
        _, saturated_energy = two_phase_saturation_energies(fluid, pressure)
        saturated_volume = two_phase_specific_volume(fluid, 1.0, pressure)
        mixed_volume = two_phase_specific_volume(fluid, min(outlet_normalized, inlet_normalized), pressure)
        vapor_volume = two_phase_specific_volume(fluid, max(outlet_normalized, inlet_normalized), pressure)
        middle = (saturated_energy + fractions[2] * min(inlet, outlet) + fractions[3] * max(inlet, outlet)) / 2
        mean_volume = (saturated_volume + fractions[2] * mixed_volume + fractions[3] * vapor_volume) / 2
    elseif 0 < outlet_normalized < 1 && 0 < inlet_normalized < 1
        _, liquid = zone_mixture(fluid, pressure, inlet_normalized, outlet_normalized)
        viscosity = liquid * zone_viscosity(fluid, 0.0, pressure) +
            (1 - liquid) * zone_viscosity(fluid, 1.0, pressure)
    end

    add_flow!(residual, view, mass_port, flow.value)
    add_flow!(residual, view, energy_port, power.value)
    add_jacobian!(jacobian, port_node(view, mass_port), rows[1], 1.0)
    add_jacobian!(jacobian, port_node(view, energy_port), rows[2], 1.0)

    # 관의 연속 밀도와 유출 포트의 밀도는 과도 상태에서 다르다.
    port_normalized = first(two_phase_normalized_energy(fluid, port_energy, node_pressure))
    port_volume = two_phase_specific_volume(fluid, port_normalized, node_pressure)
    flux = flow / pipe.area_m2
    friction = two_phase_pipe_friction(pipe, flow, volume, viscosity)
    momentum = node_pressure - pressure - abs((volume - port_volume) * flux) * flux - friction
    total = outlet + pressure * outlet_volume + (flux * outlet_volume)^2 / 2
    transfer = two_phase_port_convection(fluid, pipe.area_m2, node_pressure, node_energy, flow, power, total)
    mean_total = middle + pressure * mean_volume + (flux * mean_volume)^2 / 2
    adiabatic = port_energy + node_pressure * port_volume + (flux * port_volume)^2 / 2 - mean_total
    stamp_dual_rows!(residual, jacobian, rows, columns, (momentum, transfer, adiabatic))
    return nothing
end

function evaluate!(residual, jacobian, component::ThreeZonePipe2P, view, point, mode)
    for k in 1:2
        evaluate_zone_port!(residual, jacobian, component, view, point, k)
    end
    heat_column = view.internals[end]
    columns = (view.internals[1], view.internals[4], port_node(view, 5), heat_column)
    values = (internal(point, view, 1), internal(point, view, 4), across(point, view, 5), point.z[heat_column])
    flow_a, flow_b, ambient, heat = seed_duals(values)
    power, _ = zone_network_transfer(component, view, point, flow_a, flow_b, ambient)
    add_flow!(residual, view, 5, heat.value)
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    stamp_dual_rows!(residual, jacobian, (heat_column,), columns, (heat - power,))
    return nothing
end

function state_derivatives!(dx, component::ThreeZonePipe2P, view, point, mode)
    pipe = component.pipe
    fluid = pipe.fluid
    pressure = state(point, view, 1)
    outlet = state(point, view, 2)
    density = state(point, view, 3)
    inlet = state(point, view, 4)
    volume = pipe_2p_volume(pipe)
    mass = density * volume
    flow_a = internal(point, view, 1)
    flow_b = internal(point, view, 4)
    mass_rate = flow_a + flow_b
    power = internal(point, view, 2) + internal(point, view, 5) + internal(point, view, 7)
    outlet_rate = (power - mass_rate * outlet) / mass
    # 입구는 유입 질량과 입구 구역 체류량(전체의 1/5)으로 완화한다.
    inlet_rate = 5 * (max(flow_a, 0.0) * (across(point, view, 2) - inlet) +
        max(flow_b, 0.0) * (across(point, view, 4) - inlet)) / mass
    # 두 끝점의 밀도와 편미분을 평균한다. 연속 밀도와 표 밀도의 차는 1초 시정수로 보정한다.
    norm_in = first(two_phase_normalized_energy(fluid, inlet, pressure))
    norm_out = first(two_phase_normalized_energy(fluid, outlet, pressure))
    if 0 < min(norm_in, norm_out) < 1 && max(norm_in, norm_out) > 1
        _, fractions = zone_network_transfer(component, view, point,
            flow_a, flow_b, across(point, view, 5))
        low = min(norm_in, norm_out)
        high = max(norm_in, norm_out)
        mix_density, liquid = zone_mixture(fluid, pressure, low, 1.0)
        vapor_density = (1 / two_phase_specific_volume(fluid, 1.0, pressure) +
            1 / two_phase_specific_volume(fluid, high, pressure)) / 2
        dp_liquid, du_liquid = two_phase_density_slopes(fluid, 0.0, pressure)
        dp_vapor, du_vapor = two_phase_density_slopes(fluid, 1.0, pressure)
        dp_high, du_high = two_phase_density_slopes(fluid, high, pressure)
        mixed_dp = liquid * dp_liquid + (1 - liquid) * dp_vapor
        mixed_du = liquid * du_liquid + (1 - liquid) * du_vapor
        average = fractions[2] * mix_density + fractions[3] * vapor_density
        pressure_slope = fractions[2] * mixed_dp + fractions[3] * (dp_vapor + dp_high) / 2
        energy_slope = fractions[2] * mixed_du + fractions[3] * (du_vapor + du_high) / 2
    elseif 0 < norm_in < 1 && 0 < norm_out < 1
        average, liquid = zone_mixture(fluid, pressure, norm_in, norm_out)
        dp_liquid, du_liquid = two_phase_density_slopes(fluid, 0.0, pressure)
        dp_vapor, du_vapor = two_phase_density_slopes(fluid, 1.0, pressure)
        pressure_slope = liquid * dp_liquid + (1 - liquid) * dp_vapor
        energy_slope = liquid * du_liquid + (1 - liquid) * du_vapor
    else
        rho_in = 1 / two_phase_specific_volume(fluid, norm_in, pressure)
        rho_out = 1 / two_phase_specific_volume(fluid, norm_out, pressure)
        dp_in, du_in = two_phase_density_slopes(fluid, norm_in, pressure)
        dp_out, du_out = two_phase_density_slopes(fluid, norm_out, pressure)
        average = (rho_in + rho_out) / 2
        pressure_slope = (dp_in + dp_out) / 2
        energy_slope = (du_in + du_out) / 2
    end
    correction = density - average
    pressure_rate = (mass_rate / volume + correction - energy_slope * outlet_rate) / pressure_slope
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = outlet_rate
    dx[view.states[3]] = mass_rate / volume
    dx[view.states[4]] = inlet_rate
    # 전열면 변화는 1초 시정수로 완화한다. 기준값은 열교환량이 아닌 길이 비율에만 쓴다.
    rate = max(flow_a, flow_b, 0.0)
    mixed, vapor, _, _ = boundary_conductances(component, pressure, norm_in, norm_out, rate)
    initial_mixed, initial_vapor = reference_conductances(component, rate)
    dx[view.states[5]] = mixed / initial_mixed - state(point, view, 5)
    dx[view.states[6]] = vapor / initial_vapor - state(point, view, 6)
    return nothing
end

function component_outputs!(outputs, component::ThreeZonePipe2P, view, point, mode)
    _, fractions = zone_network_transfer(component, view, point, internal(point, view, 1), internal(point, view, 4),
        across(point, view, 5))
    for i in 1:3
        outputs[view.outputs[i]] = fractions[i]
    end
    return nothing
end

register_network_component!("three_zone_pipe_2p", ThreeZonePipe2P,
    (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds,
        shape_factor=:shape_factor, Nu_lam=:laminar_nusselt, hc_ext=:external_coefficient_W_m2K,
        fin_ratio_ext=:external_fin_ratio, fin_ratio_int=:internal_fin_ratio,
        eta_fin_ext=:external_fin_efficiency, eta_fin_int=:internal_fin_efficiency,
        energy_spec=:energy_spec, p_init=:initial_pressure_Pa, T_init=:initial_temperature_K,
        x_init=:initial_quality, alpha_init=:initial_void_fraction, h_init=:initial_enthalpy_J_kg,
        u_init=:initial_internal_energy_J_kg); symbol_keywords=(:energy_spec,))
