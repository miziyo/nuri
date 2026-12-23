# 접합부 (Simscape Fluids Thermal Liquid): T-Junction (TL), Y-Junction (TL).
# 압력 식과 흐름 모드는 T-Junction, Y-Junction (IL) (fluid_junctions.jl, fluid_junctions_y.jl)과 같고, 밀도와 동점성 계수는 포트 풍상 온도의 값이다.
# 단열이고 체적이 없다: Φ_A + Φ_B + Φ_C = 0. 포트 대류는 열액체 공통 식 (`evaluate_port_convection!`)을 쓴다.
# 포트 순서: (A 질량, A 에너지, B 질량, B 에너지, C 질량, C 에너지).
# 내부 미지수: (1–3) ṁ_A, ṁ_B, ṁ_C, (4) p_I, (5–7) Φ_A, Φ_B, Φ_C, (8) u_I, (9–11) T_cA, T_cB, T_cC.

const TL_THREE_PORTS = (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid,
    ThermalLiquidEnergy)
const TL_THREE_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX, "", THERMAL_LIQUID_ENERGY_SUFFIX, "",
    THERMAL_LIQUID_ENERGY_SUFFIX)

# 열액체 접합부. law는 등온 액체 접합부 (`TJunctionIL`, `YJunctionIL`)이고 압력 식과 모드를 정한다.
struct JunctionTL{L <: Component} <: Component
    law::L
    fluid::ThermalLiquidFluid
end

const TJunctionTL = JunctionTL{TJunctionIL}
const YJunctionTL = JunctionTL{YJunctionIL}

"""
    TJunctionTL(; keywords...)

열액체 T 접합부다. 매개변수와 모드 식은 `TJunctionIL`과 같다 (손실 꼴 `:crane`, `:custom`, `:constant`).
ρ̄, ν̄는 세 포트의 풍상 온도 T_c에서의 값의 평균이다: ρ_X = ρ(T_cX, p_X).
`:constant`의 국부 저항 X는 ρ̄_X = (ρ(T_cX, p_X) + ρ(T_cX, p_I))/2, ν_X = ν(T_cX, p_X)를 쓴다.
에너지: 포트마다 부품 안 내부 에너지 u_I와의 포트 대류 (면적은 포트 면적), Φ_A + Φ_B + Φ_C = 0.
"""
TJunctionTL(; keywords...) = JunctionTL(TJunctionIL(; keywords...), DEFAULT_THERMAL_LIQUID)

"""
    YJunctionTL(; keywords...)

열액체 Y 접합부다. 매개변수와 목표 계수는 `YJunctionIL`과 같고, 물성과 에너지 식은 `TJunctionTL`과 같다.
"""
YJunctionTL(; keywords...) = JunctionTL(YJunctionIL(; keywords...), DEFAULT_THERMAL_LIQUID)

with_domain_parameters(component::JunctionTL, port_parameters) = JunctionTL(component.law, port_parameters[1])

port_domains(::JunctionTL) = TL_THREE_PORTS
port_node_suffixes(::JunctionTL) = TL_THREE_PORT_SUFFIXES
component_internals(::JunctionTL) = 11
is_linear(::JunctionTL) = false
junction_has_modes(component::JunctionTL) = junction_has_modes(component.law)
component_states(component::JunctionTL) = component_states(component.law)
component_guards(component::JunctionTL) = component_guards(component.law)
guard_directions(component::JunctionTL) = guard_directions(component.law)
initial_mode(component::JunctionTL) = initial_mode(component.law)
initial_states(component::JunctionTL) = initial_states(component.law)

function initial_internals(component::JunctionTL)
    fluid = component.fluid
    temperature_K = fluid.atmospheric_temperature_K
    return [0.0, 0.0, 0.0, fluid.atmospheric_pressure_Pa, 0.0, 0.0, 0.0, tl_atmospheric_energy(fluid),
        temperature_K, temperature_K, temperature_K]
end

# 세 포트의 (ρ̄, ν̄) 값 (풍상 온도 T_c에서의 평균).
function junction_mean_properties(component::JunctionTL, view, point)
    fluid = component.fluid
    density = 0.0
    viscosity = 0.0
    for port in 1:3
        pressure_Pa = clamp(across(point, view, 2 * port - 1), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
        temperature_K = clamp(internal(point, view, 8 + port), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
        density += tl_density(fluid, temperature_K, pressure_Pa).value
        viscosity += tl_kinematic_viscosity(fluid, temperature_K, pressure_Pa).value
    end
    return density / 3, viscosity / 3
end

function junction_point_mode(component::JunctionTL, view, point, mode)
    law = junction_base(component.law)
    density, viscosity = junction_mean_properties(component, view, point)
    threshold = junction_reynolds_flow(law, density, viscosity, law.zero_flow_reynolds)
    flows = (internal(point, view, 1), internal(point, view, 2), internal(point, view, 3))
    return junction_flow_mode(flows, threshold, mode)
end

settled_mode(component::JunctionTL, view, point, mode) = junction_point_mode(component, view, point, mode)
next_mode(component::JunctionTL, mode, guard, view, point) = junction_point_mode(component, view, point, mode)

@inline function guards!(values, component::JunctionTL, view, point, mode)
    if !junction_has_modes(component)
        return nothing
    end
    law = junction_base(component.law)
    density, viscosity = junction_mean_properties(component, view, point)
    threshold = junction_reynolds_flow(law, density, viscosity, law.zero_flow_reynolds)
    write_junction_guards!(values, view, point, threshold)
    return nothing
end

@inline function state_derivatives!(dx, component::JunctionTL, view, point, mode)
    if junction_has_modes(component)
        law = junction_base(component.law)
        density, viscosity = junction_mean_properties(component, view, point)
        threshold = junction_reynolds_flow(law, density, viscosity, law.zero_flow_reynolds)
        write_junction_loss_derivatives!(dx, component.law, view, point, mode, threshold)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::JunctionTL, view, point, mode)
    fluid = component.fluid
    law = junction_base(component.law)
    areas = junction_port_areas(law)
    columns = view.internals

    # 절점 보존식: 질량 쪽 포트에 ṁ_X, 에너지 쪽 포트에 Φ_X.
    for port in 1:3
        add_flow!(residual, view, 2 * port - 1, internal(point, view, port))
        add_jacobian!(jacobian, port_node(view, 2 * port - 1), columns[port], 1.0)
        add_flow!(residual, view, 2 * port, internal(point, view, 4 + port))
        add_jacobian!(jacobian, port_node(view, 2 * port), columns[4 + port], 1.0)
    end

    # 압력 식 (행 1–3)과 질량 보존 (행 4).
    duals = seed_duals((across(point, view, 1), across(point, view, 3), across(point, view, 5),
        internal(point, view, 1), internal(point, view, 2), internal(point, view, 3), internal(point, view, 4),
        internal(point, view, 9), internal(point, view, 10), internal(point, view, 11)))
    pressures = (duals[1], duals[2], duals[3])
    flows = (duals[4], duals[5], duals[6])
    center_pressure = duals[7]
    temperatures = (duals[8], duals[9], duals[10])
    densities = ntuple(port -> tl_valid_property_dual(tl_density, fluid, pressures[port], temperatures[port]), 3)
    viscosities = ntuple(port -> tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressures[port],
        temperatures[port]), 3)
    if junction_has_modes(component)
        mean_density = (densities[1] + densities[2] + densities[3]) / 3
        mean_viscosity = (viscosities[1] + viscosities[2] + viscosities[3]) / 3
        threshold = junction_reynolds_flow(law, mean_density, mean_viscosity, law.critical_reynolds)
        momentum = ntuple(3) do port
            loss = state(point, view, port)
            flow = flows[port]
            pressures[port] - center_pressure - loss / (2 * mean_density * areas[port]^2) * flow * sqrt(flow^2 + threshold^2)
        end
    else
        momentum = ntuple(3) do port
            loss = law.constant_losses[port]
            center_density = tl_valid_property_dual(tl_density, fluid, center_pressure, temperatures[port])
            mean_density = (densities[port] + center_density) / 2
            diameter_m = sqrt(4 * areas[port] / π)
            difference = pressures[port] - center_pressure
            critical_pressure = mean_density / 2 * loss * (viscosities[port] * law.critical_reynolds / diameter_m)^2
            flows[port] - fitting_mass_flow(difference, mean_density, areas[port], loss, critical_pressure)
        end
    end
    mass_balance = flows[1] + flows[2] + flows[3]
    dual_columns = (port_node(view, 1), port_node(view, 3), port_node(view, 5), columns[1], columns[2], columns[3],
        columns[4], columns[9], columns[10], columns[11])
    stamp_dual_rows!(residual, jacobian, (columns[1], columns[2], columns[3], columns[4]), dual_columns,
        (momentum..., mass_balance))

    # 포트 대류 (행 5–7: 에너지 식, 행 9–11: 풍상 온도 식).
    inner_energy_J_kg = internal(point, view, 8)
    for port in 1:3
        convection_columns = ConvectionColumns(columns[port], columns[4 + port], columns[8 + port], columns[8])
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, areas[port]), view, point,
            convection_columns, 1.0, internal(point, view, port), internal(point, view, 4 + port),
            internal(point, view, 8 + port), inner_energy_J_kg, columns[4 + port], columns[8 + port],
            2 * port - 1, 2 * port)
    end
    # 단열 (행 8): Φ_A + Φ_B + Φ_C = 0.
    row = columns[8]
    residual[row] += internal(point, view, 5) + internal(point, view, 6) + internal(point, view, 7)
    for port in 1:3
        add_jacobian!(jacobian, row, columns[4 + port], 1.0)
    end
    return nothing
end

function limit_newton_step!(component::JunctionTL, view, point, step)
    fluid = component.fluid
    clip_port_temperature_steps!(step, view, 3)
    clip_newton_step!(step, view.internals[8], thermal_liquid_energy_step_limit(fluid))
    for port in 1:3
        clip_newton_step!(step, view.internals[8 + port], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    if !junction_has_modes(component)
        return nothing
    end
    law = junction_base(component.law)
    density, viscosity = junction_mean_properties(component, view, point)
    threshold = junction_reynolds_flow(law, density, viscosity, law.critical_reynolds)
    pressures = (across(point, view, 1), across(point, view, 3), across(point, view, 5))
    pressure_steps = (node_value(step, view, 1), node_value(step, view, 3), node_value(step, view, 5))
    limit_junction_flow_steps!(step, view, point, junction_port_areas(law), density, threshold, pressures,
        pressure_steps)
    return nothing
end
