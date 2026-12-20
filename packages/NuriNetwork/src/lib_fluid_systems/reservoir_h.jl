# 505b 구형 유압 저장조. 공급 압력은 고정이고 회수 배관에만 국부 저항이 있다.
"""
    ReservoirH(; pressure_Pa=0, initial_volume_m3=0.02, return_diameter_m=0.02, loss_coefficient=1)

포트는 (회수, 공급)이고 출력은 잔량 [m³]이다. 두 포트 유량은 저장조로 들어갈 때 양수다.
V̇ = qᵣ + qₛ, pₛ = p₀ 이다. 음의 잔량은 유체 부족량을 나타내며 압력에 영향을 주지 않는다.
회수 배관은 임계 레이놀즈 수 15의 고정 오리피스 식과 C_d = 1/√K를 쓴다.
"""
struct ReservoirH <: Component
    pressure_Pa::Float64
    initial_volume_m3::Float64
    return_diameter_m::Float64
    loss_coefficient::Float64
    fluid::HydraulicFluid
end

function ReservoirH(; pressure_Pa=0, initial_volume_m3=0.02, return_diameter_m=0.02, loss_coefficient=1)
    pressure = nonnegative_valve_parameter(pressure_Pa, :pressure_Pa)
    volume = nonnegative_valve_parameter(initial_volume_m3, :initial_volume_m3)
    diameter = positive_liquid_parameter(return_diameter_m, :return_diameter_m)
    loss = positive_liquid_parameter(loss_coefficient, :loss_coefficient)
    return ReservoirH(pressure, volume, diameter, loss, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::ReservoirH, properties)
    return ReservoirH(component.pressure_Pa, component.initial_volume_m3, component.return_diameter_m,
        component.loss_coefficient, properties[1])
end

port_domains(::ReservoirH) = (Hydraulic, Hydraulic)
component_internals(::ReservoirH) = 2
component_states(::ReservoirH) = 1
component_outputs(::ReservoirH) = 1
initial_states(component::ReservoirH) = [component.initial_volume_m3]
is_linear(::ReservoirH) = false

# q = C Δp/(Δp² + p_cr²)^(1/4)의 역함수와 유량 미분이다.
# Δp²의 양의 근을 택한다. q = 0에서도 기울기가 유한하며 압력 차를 빼지 않는다.
@inline function reservoir_return_loss(component, flow)
    diameter = component.return_diameter_m
    area = π * diameter^2 / 4
    scale = component.fluid.density_kg_m3 * component.loss_coefficient / 2
    transition = scale * (15 * component.fluid.kinematic_viscosity_m2_s / diameter)^2
    inverse_gain = sqrt(scale) / area
    speed = flow * inverse_gain
    magnitude = hypot(speed^2, 2 * transition)
    factor = sqrt((speed^2 + magnitude) / 2)
    return speed * factor, inverse_gain * factor * (1 + speed^2 / magnitude)
end

@inline function evaluate!(residual, jacobian, component::ReservoirH, view, point, mode)
    drop, slope = reservoir_return_loss(component, internal(point, view, 1))
    for k in 1:2
        pressure = across(point, view, k) - component.pressure_Pa
        add_flow!(residual, view, k, internal(point, view, k))
        add_equation!(residual, view, k, k == 1 ? pressure - drop : pressure)
        row = view.internals[k]
        node = port_node(view, k)
        add_jacobian!(jacobian, node, row, 1.0)
        add_jacobian!(jacobian, row, node, 1.0)
    end
    row = view.internals[1]
    add_jacobian!(jacobian, row, row, -slope)
    return nothing
end

@inline function state_derivatives!(dx, ::ReservoirH, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) + internal(point, view, 2)
    return nothing
end

@inline function component_outputs!(y, ::ReservoirH, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

register_network_component!("reservoir_h", ReservoirH,
    (press=:pressure_Pa, init_volume=:initial_volume_m3, ret_diam=:return_diameter_m, loss_coeff=:loss_coefficient))
