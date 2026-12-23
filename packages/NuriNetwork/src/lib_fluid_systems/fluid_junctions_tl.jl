# 접합부 (Simscape Fluids Thermal Liquid): T-Junction (TL), Y-Junction (TL), Cross-Junction (TL).
# 압력 식과 흐름 모드는 등온 액체 접합부 (fluid_junctions*.jl)와 같고, 밀도와 동점성 계수는 포트 풍상 온도의 값이다.
# 단열이고 체적이 없다: ΣΦ_X = 0. 포트 대류는 열액체 공통 식 (`evaluate_port_convection!`)을 쓴다.
# 포트 n개 (T, Y 3, Cross 4). 포트 순서: (A 질량, A 에너지, B 질량, B 에너지, …).
# 내부 미지수: (1–n) ṁ_X, (n + 1) p_I, (n + 1 + X) Φ_X, (2n + 2) u_I, (2n + 2 + X) T_cX.

# 열액체 접합부. law는 등온 액체 접합부 (`TJunctionIL`, `YJunctionIL`, `CrossJunctionIL`)이고 압력 식과 모드를 정한다.
struct JunctionTL{L <: Component} <: Component
    law::L
    fluid::ThermalLiquidFluid
end

const TJunctionTL = JunctionTL{TJunctionIL}
const YJunctionTL = JunctionTL{YJunctionIL}
const CrossJunctionTL = JunctionTL{CrossJunctionIL}

"""
    TJunctionTL(; keywords...)

열액체 T 접합부다. 매개변수와 모드 식은 `TJunctionIL`과 같다 (손실 꼴 `:crane`, `:custom`, `:constant`).
ρ̄, ν̄는 포트들의 풍상 온도 T_c에서의 값의 평균이다: ρ_X = ρ(T_cX, p_X).
`:constant`의 국부 저항 X는 ρ̄_X = (ρ(T_cX, p_X) + ρ(T_cX, p_I))/2, ν_X = ν(T_cX, p_X)를 쓴다.
에너지: 포트마다 부품 안 내부 에너지 u_I와의 포트 대류 (면적은 포트 면적), ΣΦ_X = 0.
"""
TJunctionTL(; keywords...) = JunctionTL(TJunctionIL(; keywords...), DEFAULT_THERMAL_LIQUID)

"""
    YJunctionTL(; keywords...)

열액체 Y 접합부다. 매개변수와 목표 계수는 `YJunctionIL`과 같고, 물성과 에너지 식은 `TJunctionTL`과 같다.
"""
YJunctionTL(; keywords...) = JunctionTL(YJunctionIL(; keywords...), DEFAULT_THERMAL_LIQUID)

"""
    CrossJunctionTL(; keywords...)

열액체 십자 접합부다. 매개변수와 목표 계수는 `CrossJunctionIL`과 같고, 물성과 에너지 식은 `TJunctionTL`과 같다.
"""
CrossJunctionTL(; keywords...) = JunctionTL(CrossJunctionIL(; keywords...), DEFAULT_THERMAL_LIQUID)

with_domain_parameters(component::JunctionTL, port_parameters) = JunctionTL(component.law, port_parameters[1])

port_domains(component::JunctionTL) =
    ntuple(k -> isodd(k) ? ThermalLiquid : ThermalLiquidEnergy, 2 * junction_port_count(component.law))
port_node_suffixes(component::JunctionTL) =
    ntuple(k -> isodd(k) ? "" : THERMAL_LIQUID_ENERGY_SUFFIX, 2 * junction_port_count(component.law))
component_internals(component::JunctionTL) = 3 * junction_port_count(component.law) + 2
is_linear(::JunctionTL) = false
junction_has_modes(component::JunctionTL) = junction_has_modes(component.law)
component_states(component::JunctionTL) = component_states(component.law)
component_guards(component::JunctionTL) = component_guards(component.law)
guard_directions(component::JunctionTL) = guard_directions(component.law)
initial_mode(component::JunctionTL) = initial_mode(component.law)
initial_states(component::JunctionTL) = initial_states(component.law)

function initial_internals(component::JunctionTL)
    fluid = component.fluid
    count = junction_port_count(component.law)
    return [zeros(count); fluid.atmospheric_pressure_Pa; zeros(count); tl_atmospheric_energy(fluid);
        fill(fluid.atmospheric_temperature_K, count)]
end

# 포트들의 (ρ̄, ν̄) 값 (풍상 온도 T_c에서의 평균).
function junction_mean_properties(component::JunctionTL, view, point)
    fluid = component.fluid
    count = junction_port_count(component.law)
    density = 0.0
    viscosity = 0.0
    for port in 1:count
        pressure_Pa = clamp(across(point, view, 2 * port - 1), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
        temperature_K = clamp(internal(point, view, 2 * count + 2 + port), fluid.minimum_temperature_K,
            fluid.maximum_temperature_K)
        density += tl_density(fluid, temperature_K, pressure_Pa).value
        viscosity += tl_kinematic_viscosity(fluid, temperature_K, pressure_Pa).value
    end
    return density / count, viscosity / count
end

# 모드 문턱 ṁ_0 (Re_0)의 값.
function junction_tl_zero_flow(component::JunctionTL, view, point)
    law = component.law
    density, viscosity = junction_mean_properties(component, view, point)
    return junction_law_reynolds_flow(law, density, viscosity, junction_zero_flow_reynolds(law))
end

function junction_point_mode(component::JunctionTL, view, point, mode)
    flows = ntuple(port -> internal(point, view, port), junction_port_count(component.law))
    return junction_mode_from_flows(component.law, flows, junction_tl_zero_flow(component, view, point), mode)
end

settled_mode(component::JunctionTL, view, point, mode) = junction_point_mode(component, view, point, mode)
next_mode(component::JunctionTL, mode, guard, view, point) = junction_point_mode(component, view, point, mode)

@inline function guards!(values, component::JunctionTL, view, point, mode)
    if !junction_has_modes(component)
        return nothing
    end
    write_junction_guards!(values, view, point, junction_tl_zero_flow(component, view, point),
        junction_port_count(component.law))
    return nothing
end

@inline function state_derivatives!(dx, component::JunctionTL, view, point, mode)
    if junction_has_modes(component)
        write_junction_loss_derivatives!(dx, component.law, view, point, mode,
            junction_tl_zero_flow(component, view, point))
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::JunctionTL, view, point, mode)
    fluid = component.fluid
    law = component.law
    count = junction_port_count(law)
    areas = junction_port_areas(law)
    columns = view.internals
    center = count + 1
    inner = 2 * count + 2

    # 절점 보존식: 질량 쪽 포트에 ṁ_X, 에너지 쪽 포트에 Φ_X.
    for port in 1:count
        add_flow!(residual, view, 2 * port - 1, internal(point, view, port))
        add_jacobian!(jacobian, port_node(view, 2 * port - 1), columns[port], 1.0)
        add_flow!(residual, view, 2 * port, internal(point, view, center + port))
        add_jacobian!(jacobian, port_node(view, 2 * port), columns[center + port], 1.0)
    end

    # 압력 식 (행 1–n)과 질량 보존 (행 n + 1). 이중수: (p_X, ṁ_X, p_I, T_cX).
    duals = seed_duals((ntuple(port -> across(point, view, 2 * port - 1), count)...,
        ntuple(port -> internal(point, view, port), count)..., internal(point, view, center),
        ntuple(port -> internal(point, view, inner + port), count)...))
    pressures = ntuple(port -> duals[port], count)
    flows = ntuple(port -> duals[count + port], count)
    center_pressure = duals[2 * count + 1]
    temperatures = ntuple(port -> duals[2 * count + 1 + port], count)
    densities = ntuple(port -> tl_valid_property_dual(tl_density, fluid, pressures[port], temperatures[port]), count)
    viscosities = ntuple(port -> tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressures[port],
        temperatures[port]), count)
    if junction_has_modes(component)
        mean_density = sum(densities) / count
        mean_viscosity = sum(viscosities) / count
        threshold = junction_law_reynolds_flow(law, mean_density, mean_viscosity, junction_critical_reynolds(law))
        momentum = ntuple(count) do port
            loss = state(point, view, port)
            flow = flows[port]
            pressures[port] - center_pressure - loss / (2 * mean_density * areas[port]^2) * flow * sqrt(flow^2 + threshold^2)
        end
    else
        base = junction_base(law)
        momentum = ntuple(count) do port
            loss = base.constant_losses[port]
            center_density = tl_valid_property_dual(tl_density, fluid, center_pressure, temperatures[port])
            mean_density = (densities[port] + center_density) / 2
            diameter_m = sqrt(4 * areas[port] / π)
            difference = pressures[port] - center_pressure
            critical_pressure = mean_density / 2 * loss * (viscosities[port] * base.critical_reynolds / diameter_m)^2
            flows[port] - fitting_mass_flow(difference, mean_density, areas[port], loss, critical_pressure)
        end
    end
    mass_balance = sum(flows)
    dual_columns = (ntuple(port -> port_node(view, 2 * port - 1), count)..., ntuple(port -> columns[port], count)...,
        columns[center], ntuple(port -> columns[inner + port], count)...)
    stamp_dual_rows!(residual, jacobian, ntuple(row -> columns[row], count + 1), dual_columns,
        (momentum..., mass_balance))

    # 포트 대류 (행 n + 1 + X: 에너지 식, 행 2n + 2 + X: 풍상 온도 식).
    inner_energy_J_kg = internal(point, view, inner)
    for port in 1:count
        convection_columns = ConvectionColumns(columns[port], columns[center + port], columns[inner + port],
            columns[inner])
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, areas[port]), view, point,
            convection_columns, 1.0, internal(point, view, port), internal(point, view, center + port),
            internal(point, view, inner + port), inner_energy_J_kg, columns[center + port], columns[inner + port],
            2 * port - 1, 2 * port)
    end
    # 단열 (행 2n + 2): ΣΦ_X = 0.
    row = columns[inner]
    for port in 1:count
        residual[row] += internal(point, view, center + port)
        add_jacobian!(jacobian, row, columns[center + port], 1.0)
    end
    return nothing
end

function limit_newton_step!(component::JunctionTL, view, point, step)
    fluid = component.fluid
    law = component.law
    count = junction_port_count(law)
    inner = 2 * count + 2
    clip_port_temperature_steps!(step, view, count)
    clip_newton_step!(step, view.internals[inner], thermal_liquid_energy_step_limit(fluid))
    for port in 1:count
        clip_newton_step!(step, view.internals[inner + port], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    if !junction_has_modes(component)
        return nothing
    end
    density, viscosity = junction_mean_properties(component, view, point)
    threshold = junction_law_reynolds_flow(law, density, viscosity, junction_critical_reynolds(law))
    pressures = ntuple(port -> across(point, view, 2 * port - 1), count)
    pressure_steps = ntuple(port -> node_value(step, view, 2 * port - 1), count)
    limit_junction_flow_steps!(step, view, point, junction_port_areas(law), density, threshold, pressures,
        pressure_steps)
    return nothing
end
