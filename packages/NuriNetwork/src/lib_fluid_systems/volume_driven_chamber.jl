# 502i 비압축 열액체 챔버. 기계 변위에 따른 질량은 공칭 밀도로 정하고 온도는 에너지 보존으로 푼다.
# p*는 온도에 따라 변하는 보조 압력이고, 기계적인 힘과 포트 대류에는 실제 압력 p를 쓴다.
struct VolumeDrivenChamberTL <: Component
    chamber::TranslationalMechanicalConverterTL
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    nominal_density_kg_m3::Float64
end

function VolumeDrivenChamberTL(chamber, nominal_pressure_Pa, nominal_temperature_K)
    pressure = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    temperature = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
    fluid = chamber.fluid
    if pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(ArgumentError("nominal pressure outside thermal liquid range"))
    end
    if temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(ArgumentError("nominal temperature outside thermal liquid range"))
    end
    density = tl_density(fluid, temperature, pressure).value
    return VolumeDrivenChamberTL(chamber, pressure, temperature, density)
end

function with_domain_parameters(component::VolumeDrivenChamberTL, parameters)
    chamber = with_domain_parameters(component.chamber, parameters)
    return VolumeDrivenChamberTL(chamber, component.nominal_pressure_Pa, component.nominal_temperature_K)
end

port_domains(component::VolumeDrivenChamberTL) = port_domains(component.chamber)
port_node_suffixes(component::VolumeDrivenChamberTL) = port_node_suffixes(component.chamber)
component_internals(::VolumeDrivenChamberTL) = 5
component_states(::VolumeDrivenChamberTL) = 3
initial_states(component::VolumeDrivenChamberTL) = initial_states(component.chamber)
is_linear(::VolumeDrivenChamberTL) = false

function initial_internals(component::VolumeDrivenChamberTL)
    chamber = component.chamber
    energy = tl_internal_energy(chamber.fluid, chamber.initial_temperature_K, chamber.initial_pressure_Pa).value
    return [0.0, 0.0, chamber.initial_temperature_K, 0.0, energy]
end

function limit_newton_step!(component::VolumeDrivenChamberTL, view, point, step)
    return limit_newton_step!(component.chamber, view, point, step)
end

@inline function evaluate!(residual, jacobian, component::VolumeDrivenChamberTL, view, point, mode)
    chamber = component.chamber
    fluid = chamber.fluid
    pressure = across(point, view, 1)
    temperature = state(point, view, 2)
    flow, energy, port_temperature, heat, inner = view.internals
    mass_rate = point.z[flow]
    velocity = across(point, view, 3) - across(point, view, 4)
    mass_gain = component.nominal_density_kg_m3 * chamber.gain
    # ṁ = ρ₀ S ε (v_R − v_C), Φ는 유동 방향과 포트 전도로 결정한다.
    add_flow!(residual, view, 1, mass_rate)
    add_flow!(residual, view, 2, point.z[energy])
    add_jacobian!(jacobian, port_node(view, 1), flow, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy, 1.0)
    residual[flow] += mass_rate - mass_gain * velocity
    add_jacobian!(jacobian, flow, flow, 1.0)
    add_jacobian!(jacobian, flow, port_node(view, 3), -mass_gain)
    add_jacobian!(jacobian, flow, port_node(view, 4), mass_gain)

    # u(T,p)를 독립 미지수로 두어 대류 식에 실제 압력의 미분이 전달되게 한다.
    liquid_energy = tl_internal_energy(fluid, temperature, pressure)
    residual[inner] += point.z[inner] - liquid_energy.value
    add_jacobian!(jacobian, inner, inner, 1.0)
    add_jacobian!(jacobian, inner, port_node(view, 1), -liquid_energy.slope_p)
    columns = ConvectionColumns(flow, energy, port_temperature, inner)
    conductance = port_conductance(fluid, chamber.port_area_m2)
    evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns, 1.0,
        mass_rate, point.z[energy], point.z[port_temperature], point.z[inner], energy, port_temperature, 1, 2)
    force = chamber.gain * (chamber.used_environment_pressure_Pa - pressure)
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)
    add_jacobian!(jacobian, port_node(view, 3), port_node(view, 1), -chamber.gain)
    add_jacobian!(jacobian, port_node(view, 4), port_node(view, 1), chamber.gain)
    add_flow!(residual, view, 5, point.z[heat])
    add_jacobian!(jacobian, port_node(view, 5), heat, 1.0)
    residual[heat] += across(point, view, 5) - temperature
    add_jacobian!(jacobian, heat, port_node(view, 5), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::VolumeDrivenChamberTL, view, point, mode)
    chamber = component.chamber
    fluid = chamber.fluid
    reference = state(point, view, 1)
    temperature = state(point, view, 2)
    position = state(point, view, 3)
    velocity = across(point, view, 3) - across(point, view, 4)
    volume = chamber.dead_volume_m3 + chamber.gain * position
    rate = chamber.gain * velocity
    energy = tl_internal_energy(fluid, temperature, reference).value
    density = tl_density(fluid, temperature, reference).value
    # 같은 질량을 담는 유효 체적으로 바꾸면 기존 챔버의 열용량 식을 그대로 쓸 수 있다.
    equivalent_volume = volume * component.nominal_density_kg_m3 / density
    stored = internal(point, view, 2) + internal(point, view, 4) -
        (across(point, view, 1) + component.nominal_density_kg_m3 * energy) * rate
    pressure_rate, temperature_rate = chamber_rates(fluid, equivalent_volume, reference, temperature, 0.0, stored)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = velocity
    return nothing
end
