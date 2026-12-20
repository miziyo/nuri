# 501g 상부 탱크가 비면 아래쪽 포트만 열어 두는 저압 수직관. 포트는 A, B 순이다.
"""
    PartiallyFilledVerticalPipeLP(; length_m=100, added_length_m=50, diameter_m=0.1,
        height_a_m=50, height_b_m=0, minimum_volume_m3=1e-4, ...)

처음에는 가득 찬 관이다. 입력은 상부 탱크 체적 [m³], 출력은 B에서 잰 액면 높이 [m]다.
관내 체적 V [m³]는 dV/dt = q_A − q_B를 따른다. q_A는 위에서 들어오는 유량,
q_B는 아래로 나가는 유량 [m³/s]이다. 젖은 비율 r = V/(A L)을 마찰 길이와 수두에 곱한다.
유체 압축성과 관성은 제외하며, 아래쪽 포트가 잠겨 있어야 한다.
"""
struct PartiallyFilledVerticalPipeLP <: Component
    tube::HydraulicResistiveTube
    capacity_m3::Float64
    minimum_volume_m3::Float64
    drop_m::Float64
    gravity_m_s2::Float64
end

function PartiallyFilledVerticalPipeLP(; cross_section=:circular, diameter_m=0.1, area_m2=0.08,
        hydraulic_diameter_m=0.1, shape_factor=64, length_m=100, added_length_m=50, roughness_m=5e-5,
        laminar_reynolds=2000, turbulent_reynolds=4000, height_a_m=50, height_b_m=0,
        minimum_volume_m3=1e-4, gravity_m_s2=9.80665)
    pipe_length = positive_liquid_parameter(length_m, :length_m)
    tube = HydraulicResistiveTube(; cross_section, diameter_m, area_m2, hydraulic_diameter_m, shape_factor,
        length_m=pipe_length, added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds)
    drop = liquid_parameter(height_a_m, :height_a_m) - liquid_parameter(height_b_m, :height_b_m)
    if drop <= 0 || drop > pipe_length
        throw(ArgumentError("height_a_m - height_b_m must be positive and at most length_m"))
    end
    lower, upper, _, upper_factor, factor_slope = partial_transition_lp(tube)
    if 2 * upper_factor + upper * factor_slope <= 0 || !isfinite(upper_factor) || !isfinite(lower)
        throw(ArgumentError("friction settings must give a strictly increasing transition pressure loss"))
    end
    gravity = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    minimum_volume = positive_liquid_parameter(minimum_volume_m3, :minimum_volume_m3)
    capacity = pipe_length * tube.area_m2
    if !isfinite(capacity) || minimum_volume >= capacity
        throw(ArgumentError("pipe volume must be finite and exceed minimum_volume_m3"))
    end
    return PartiallyFilledVerticalPipeLP(tube, capacity, minimum_volume, drop, gravity)
end

port_domains(::PartiallyFilledVerticalPipeLP) = (Hydraulic, Hydraulic)
component_inputs(::PartiallyFilledVerticalPipeLP) = 1
component_outputs(::PartiallyFilledVerticalPipeLP) = 1
component_states(::PartiallyFilledVerticalPipeLP) = 1
initial_states(c::PartiallyFilledVerticalPipeLP) = [c.capacity_m3]
is_linear(::PartiallyFilledVerticalPipeLP) = false

function with_domain_parameters(c::PartiallyFilledVerticalPipeLP, ports)
    return PartiallyFilledVerticalPipeLP(with_domain_parameters(c.tube, ports), c.capacity_m3,
        c.minimum_volume_m3, c.drop_m, c.gravity_m_s2)
end

@inline function wet_fraction_lp(c, volume)
    return clamp(volume, c.minimum_volume_m3, c.capacity_m3) / c.capacity_m3
end

# 이 블록은 저항관과 달리 양쪽 경계에서 구한 Darcy 마찰 계수를 직선으로 잇는다.
@inline function partial_transition_lp(tube)
    lower = tube.laminar_reynolds
    upper = tube.turbulent_reynolds
    first_factor = tube.shape_factor / lower
    last_factor = inv((1.8 * log10(6.9 / upper + tube.roughness_term))^2)
    slope = (last_factor - first_factor) / (upper - lower)
    return lower, upper, first_factor, last_factor, slope
end

@inline function partial_friction_flow_lp(tube, pressure)
    lower, upper, first_factor, last_factor, slope = partial_transition_lp(tube)
    diameter = tube.hydraulic_diameter_m
    viscosity = tube.fluid.kinematic_viscosity_m2_s
    # 유량 = Re A ν/D, 손실 = K f Re². 천이 구간에서만 3차식을 푼다.
    scale = tube.fluid.density_kg_m3 * tube.effective_length_m * viscosity^2 / (2 * diameter^3)
    target = abs(pressure) / scale
    if target <= first_factor * lower^2 || target >= last_factor * upper^2
        return hydraulic_pipe_flow(tube, pressure)
    end
    left = lower
    right = upper
    reynolds = (left + right) / 2
    for i in 1:80
        factor = first_factor + slope * (reynolds - lower)
        error = factor * reynolds^2 - target
        derivative = reynolds * (2 * factor + slope * reynolds)
        if abs(error) <= 32 * eps(target)
            flow_scale = tube.area_m2 * viscosity / diameter
            return copysign(flow_scale * reynolds, pressure), flow_scale / (scale * derivative)
        end
        if error < 0
            left = reynolds
        else
            right = reynolds
        end
        trial = reynolds - error / derivative
        reynolds = left < trial < right ? trial : (left + right) / 2
    end
    throw(ErrorException("partially filled pipe friction solve did not converge"))
end

@inline function partial_pipe_flows_lp(c, view, point)
    volume = state(point, view, 1)
    upstream = input(point, view, 1)
    if !isfinite(volume) || !isfinite(upstream)
        throw(DomainError((volume, upstream), "pipe and tank volumes must be finite"))
    end
    # Δp_f(q, r L) = r Δp_f(q, L)이므로 젖은 비율로 차압을 나누면 기존 관 식을 쓸 수 있다.
    fraction = wet_fraction_lp(c, volume)
    head = c.tube.fluid.density_kg_m3 * c.gravity_m_s2 * c.drop_m
    pressure = across_difference(point, view) / fraction + head
    flow, derivative = partial_friction_flow_lp(c.tube, pressure)
    slope = derivative / fraction
    # 역류 때는 아래에서부터 관을 채운 다음 남는 유량만 상부 탱크로 보낸다.
    open_a = pressure < 0 ? volume > c.capacity_m3 : upstream > c.minimum_volume_m3
    open_b = pressure < 0 || volume > c.minimum_volume_m3
    qa = open_a ? flow : 0.0
    qb = open_b ? flow : 0.0
    return qa, qb, open_a ? slope : 0.0, open_b ? slope : 0.0
end

@inline function evaluate!(residual, jacobian, c::PartiallyFilledVerticalPipeLP, view, point, mode)
    qa, qb, da, db = partial_pipe_flows_lp(c, view, point)
    add_flow!(residual, view, 1, qa)
    add_flow!(residual, view, 2, -qb)
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    add_jacobian!(jacobian, node_a, node_a, da)
    add_jacobian!(jacobian, node_a, node_b, -da)
    add_jacobian!(jacobian, node_b, node_a, -db)
    add_jacobian!(jacobian, node_b, node_b, db)
    return nothing
end

@inline function state_derivatives!(dx, c::PartiallyFilledVerticalPipeLP, view, point, mode)
    qa, qb, _, _ = partial_pipe_flows_lp(c, view, point)
    dx[view.states[1]] = qa - qb
    return nothing
end

function component_outputs!(y, c::PartiallyFilledVerticalPipeLP, view, point, mode)
    y[view.outputs[1]] = c.drop_m * wet_fraction_lp(c, state(point, view, 1))
    return nothing
end

register_network_component!("partially_filled_vertical_pipe_lp", PartiallyFilledVerticalPipeLP,
    (; LOW_PRESSURE_PIPE_KEYS..., elevation_A=:height_a_m, elevation_B=:height_b_m,
        minimum_volume=:minimum_volume_m3); symbol_keywords=(:cross_section,))
