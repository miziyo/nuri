# 열액체의 압력·유량 원천과 유량, 압력·온도, 열역학 물성, 수송 물성 센서를 정의한다.

"""
    PressureSourceTL(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic, area_m2=0.01)

포트 사이 압력 차 p_B − p_A = Δp를 정한다. `:constant`는 pressure_differential_Pa, `:controlled`는 입력 u [Pa]다.
A로 들어가는 질량 유량 ṁ은 B에서 나간다. 에너지 균형은 Φ_A + Φ_B + P = 0이다.
`:isentropic`이면 흐름에 더하는 일률 P = ṁ Δp/ρ̄ [W] (ρ̄는 두 포트 풍상 밀도 평균), `:none`이면 P = 0이다.
내부 미지수와 대류 식은 `evaluate_two_port_steady!`와 같다.
"""
struct PressureSourceTL <: Component
    controlled::Bool
    pressure_differential_Pa::Float64
    isentropic::Bool
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function PressureSourceTL(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    pressure_differential_Pa = liquid_parameter(pressure_differential_Pa, :pressure_differential_Pa)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    return PressureSourceTL(source_type === :controlled, pressure_differential_Pa, power_spec === :isentropic,
        area_m2, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::PressureSourceTL, port_parameters)
    return PressureSourceTL(component.controlled, component.pressure_differential_Pa, component.isentropic,
        component.area_m2, port_parameters[1])
end

port_domains(::PressureSourceTL) = TL_TWO_PORTS
port_node_suffixes(::PressureSourceTL) = TL_TWO_PORT_SUFFIXES
component_internals(::PressureSourceTL) = 6
limit_newton_step!(component::PressureSourceTL, view, p, step) = limit_two_port_steady_step!(step, component.fluid, view)
component_inputs(component::PressureSourceTL) = component.controlled ? 1 : 0
is_linear(::PressureSourceTL) = false
initial_internals(component::PressureSourceTL) = two_port_steady_start(component.fluid)

# 일률 P = ṁ Δp/ρ̄의 편미분을 에너지 균형 식 2에 더한다. Δp = p_B − p_A이고 Δp가 상수이면 slope_difference = 0이다.
@inline function add_isentropic_power!(residual, jacobian, view, point, density_a, density_b, difference_Pa,
        difference_depends_on_pressure)
    row = view.internals[2]
    mass_flow_kg_s = internal(point, view, 1)
    average_density = (density_a.value + density_b.value) / 2
    power_W = mass_flow_kg_s * difference_Pa / average_density
    residual[row] += power_W
    add_jacobian!(jacobian, row, view.internals[1], difference_Pa / average_density)
    # ∂P/∂ρ̄ = −P/ρ̄, ρ̄ = (ρ_cA + ρ_cB)/2.
    density_slope = -power_W / average_density / 2
    pressure_a_slope = density_slope * density_a.slope_p
    pressure_b_slope = density_slope * density_b.slope_p
    if difference_depends_on_pressure
        pressure_a_slope -= mass_flow_kg_s / average_density
        pressure_b_slope += mass_flow_kg_s / average_density
    end
    add_jacobian!(jacobian, row, port_node(view, 1), pressure_a_slope)
    add_jacobian!(jacobian, row, port_node(view, 3), pressure_b_slope)
    add_jacobian!(jacobian, row, view.internals[5], density_slope * density_a.slope_T)
    add_jacobian!(jacobian, row, view.internals[6], density_slope * density_b.slope_T)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PressureSourceTL, view, point, mode)
    fluid = component.fluid
    density_a, density_b = evaluate_two_port_steady!(residual, jacobian, fluid,
        port_conductance(fluid, component.area_m2), view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    if component.controlled
        differential_Pa = input(point, view, 1)
    else
        differential_Pa = component.pressure_differential_Pa
    end
    if component.isentropic
        add_isentropic_power!(residual, jacobian, view, point, density_a, density_b, differential_Pa, false)
    end
    # 식 1: p_B − p_A − Δp = 0.
    row = view.internals[1]
    residual[row] += across(point, view, 3) - across(point, view, 1) - differential_Pa
    add_jacobian!(jacobian, row, port_node(view, 3), 1.0)
    add_jacobian!(jacobian, row, port_node(view, 1), -1.0)
    return nothing
end

"""
    FlowRateSourceTL(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        power_spec=:isentropic, area_m2=0.01)

포트 A에서 부품으로 들어가 B로 나가는 질량 유량 ṁ을 정한다. `:mass`는 ṁ = 지정값 [kg/s]다.
`:volumetric`은 부피 유량 V [m³/s]로 V ≥ 0이면 ṁ = V ρ_cB, V < 0이면 ṁ = V ρ_cA다 (풍상 온도의 밀도).
`:constant`는 매개변수, `:controlled`는 입력 u를 쓴다. 에너지 균형은 Φ_A + Φ_B + P = 0이고
`:isentropic`이면 P = ṁ (p_B − p_A)/ρ̄, `:none`이면 P = 0이다.
"""
struct FlowRateSourceTL <: Component
    controlled::Bool
    volumetric::Bool
    flow_value::Float64
    isentropic::Bool
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function FlowRateSourceTL(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        power_spec=:isentropic, area_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    flow_type = liquid_choice(flow_type, :flow_type, (:mass, :volumetric))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    volumetric_flow_m3_s = liquid_parameter(volumetric_flow_m3_s, :volumetric_flow_m3_s)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    volumetric = flow_type === :volumetric
    flow_value = volumetric ? volumetric_flow_m3_s : mass_flow_kg_s
    return FlowRateSourceTL(source_type === :controlled, volumetric, flow_value, power_spec === :isentropic,
        area_m2, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::FlowRateSourceTL, port_parameters)
    return FlowRateSourceTL(component.controlled, component.volumetric, component.flow_value, component.isentropic,
        component.area_m2, port_parameters[1])
end

port_domains(::FlowRateSourceTL) = TL_TWO_PORTS
port_node_suffixes(::FlowRateSourceTL) = TL_TWO_PORT_SUFFIXES
component_internals(::FlowRateSourceTL) = 6
limit_newton_step!(component::FlowRateSourceTL, view, p, step) = limit_two_port_steady_step!(step, component.fluid, view)
component_inputs(component::FlowRateSourceTL) = component.controlled ? 1 : 0
is_linear(::FlowRateSourceTL) = false
initial_internals(component::FlowRateSourceTL) = two_port_steady_start(component.fluid)

@inline function evaluate!(residual, jacobian, component::FlowRateSourceTL, view, point, mode)
    fluid = component.fluid
    density_a, density_b = evaluate_two_port_steady!(residual, jacobian, fluid,
        port_conductance(fluid, component.area_m2), view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    if component.isentropic
        difference_Pa = across(point, view, 3) - across(point, view, 1)
        add_isentropic_power!(residual, jacobian, view, point, density_a, density_b, difference_Pa, true)
    end
    if component.controlled
        flow_value = input(point, view, 1)
    else
        flow_value = component.flow_value
    end
    # 식 1: ṁ − 지정 질량 유량 = 0.
    row = view.internals[1]
    residual[row] += internal(point, view, 1)
    add_jacobian!(jacobian, row, view.internals[1], 1.0)
    if !component.volumetric
        residual[row] -= flow_value
        return nothing
    end
    # 부피 유량은 흘러 들어가는 쪽 (V ≥ 0이면 B, 아니면 A)의 풍상 밀도로 질량 유량이 된다.
    if flow_value >= 0
        density = density_b
        pressure_port = 3
        temperature_column = view.internals[6]
    else
        density = density_a
        pressure_port = 1
        temperature_column = view.internals[5]
    end
    residual[row] -= flow_value * density.value
    add_jacobian!(jacobian, row, port_node(view, pressure_port), -flow_value * density.slope_p)
    add_jacobian!(jacobian, row, temperature_column, -flow_value * density.slope_T)
    return nothing
end

"""
    FlowRateSensorTL(; mass_flow=true, volumetric_flow=false, energy_flow=true)

p_A = p_B, T_A = T_B를 유지하며 A에서 B로 흐르는 질량 유량 ṁ과 에너지 유량 Φ (내부 미지수)를 잰다.
켠 출력만 이 순서로 낸다: ṁ [kg/s], ṁ/ρ(T_A, p_A) [m³/s], Φ [W]. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct FlowRateSensorTL <: Component
    measures::NTuple{3, Bool}
    fluid::ThermalLiquidFluid
end

function FlowRateSensorTL(; mass_flow=true, volumetric_flow=false, energy_flow=true)
    measures = (liquid_flag(mass_flow, :mass_flow), liquid_flag(volumetric_flow, :volumetric_flow),
        liquid_flag(energy_flow, :energy_flow))
    if !any(measures)
        throw(ArgumentError("FlowRateSensorTL needs at least one measured flow"))
    end
    return FlowRateSensorTL(measures, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::FlowRateSensorTL, port_parameters)
    return FlowRateSensorTL(component.measures, port_parameters[1])
end

port_domains(::FlowRateSensorTL) = TL_TWO_PORTS
port_node_suffixes(::FlowRateSensorTL) = TL_TWO_PORT_SUFFIXES
component_internals(::FlowRateSensorTL) = 2
component_outputs(component::FlowRateSensorTL) = count(component.measures)

@inline function evaluate!(residual, jacobian, ::FlowRateSensorTL, view, point, mode)
    columns = view.internals
    mass_flow_kg_s = internal(point, view, 1)
    energy_flow_W = internal(point, view, 2)
    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 3, -mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_flow!(residual, view, 4, -energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 3), columns[1], -1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[2], -1.0)
    # p_A − p_B = 0, T_A − T_B = 0.
    residual[columns[1]] += across(point, view, 1) - across(point, view, 3)
    add_jacobian!(jacobian, columns[1], port_node(view, 1), 1.0)
    add_jacobian!(jacobian, columns[1], port_node(view, 3), -1.0)
    residual[columns[2]] += across(point, view, 2) - across(point, view, 4)
    add_jacobian!(jacobian, columns[2], port_node(view, 2), 1.0)
    add_jacobian!(jacobian, columns[2], port_node(view, 4), -1.0)
    return nothing
end

@inline function component_outputs!(y, component::FlowRateSensorTL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    density = tl_density(component.fluid, across(point, view, 2), across(point, view, 1)).value
    values = (mass_flow_kg_s, mass_flow_kg_s / density, internal(point, view, 2))
    output = 0
    for k in 1:3
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

"""
    PressureTemperatureSensorTL(; reference=:absolute, pressure=true, pressure_spec=:absolute, temperature=false)

유량은 0이다. `reference = :difference`이면 포트 A, B로 압력 p_A − p_B와 온도 T_A − T_B를 잰다.
`:absolute`이면 포트 A 하나로 압력 p_A (`pressure_spec = :absolute`) 또는 p_A − p_atm (`:gauge`)과
온도 T_A를 잰다. 켠 출력만 (압력 [Pa], 온도 [K]) 순서로 낸다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct PressureTemperatureSensorTL <: Component
    difference::Bool
    gauge::Bool
    pressure::Bool
    temperature::Bool
    fluid::ThermalLiquidFluid
end

function PressureTemperatureSensorTL(; reference=:absolute, pressure=true, pressure_spec=:absolute,
        temperature=false)
    reference = liquid_choice(reference, :reference, (:absolute, :difference))
    pressure = liquid_flag(pressure, :pressure)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:absolute, :gauge))
    temperature = liquid_flag(temperature, :temperature)
    if !pressure && !temperature
        throw(ArgumentError("PressureTemperatureSensorTL needs pressure or temperature"))
    end
    return PressureTemperatureSensorTL(reference === :difference, pressure_spec === :gauge, pressure, temperature,
        DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::PressureTemperatureSensorTL, port_parameters)
    return PressureTemperatureSensorTL(component.difference, component.gauge, component.pressure,
        component.temperature, port_parameters[1])
end

port_domains(component::PressureTemperatureSensorTL) = component.difference ? TL_TWO_PORTS : TL_PORT
port_node_suffixes(component::PressureTemperatureSensorTL) =
    component.difference ? TL_TWO_PORT_SUFFIXES : TL_PORT_SUFFIXES
component_outputs(component::PressureTemperatureSensorTL) = Int(component.pressure) + Int(component.temperature)
evaluate!(residual, jacobian, ::PressureTemperatureSensorTL, view, point, mode) = nothing

@inline function component_outputs!(y, component::PressureTemperatureSensorTL, view, point, mode)
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    if component.difference
        pressure_Pa -= across(point, view, 3)
        temperature_K -= across(point, view, 4)
    elseif component.gauge
        pressure_Pa -= component.fluid.atmospheric_pressure_Pa
    end
    output = 0
    if component.pressure
        output += 1
        y[view.outputs[output]] = pressure_Pa
    end
    if component.temperature
        output += 1
        y[view.outputs[output]] = temperature_K
    end
    return nothing
end

"""
    ThermodynamicPropertiesSensorTL(; internal_energy=false, density=true, specific_heat=false)

포트 A의 (T_A, p_A)에서 표 물성을 잰다 (선형 연장). 유량은 0이다. 켠 출력만 이 순서로 낸다:
내부 에너지 u [J/kg], 밀도 ρ [kg/m³], 정압 비열 c_p [J/(kg·K)]. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct ThermodynamicPropertiesSensorTL <: Component
    measures::NTuple{3, Bool}
    fluid::ThermalLiquidFluid
end

function ThermodynamicPropertiesSensorTL(; internal_energy=false, density=true, specific_heat=false)
    measures = (liquid_flag(internal_energy, :internal_energy), liquid_flag(density, :density),
        liquid_flag(specific_heat, :specific_heat))
    if !any(measures)
        throw(ArgumentError("ThermodynamicPropertiesSensorTL needs at least one measured property"))
    end
    return ThermodynamicPropertiesSensorTL(measures, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::ThermodynamicPropertiesSensorTL, port_parameters)
    return ThermodynamicPropertiesSensorTL(component.measures, port_parameters[1])
end

port_domains(::ThermodynamicPropertiesSensorTL) = TL_PORT
port_node_suffixes(::ThermodynamicPropertiesSensorTL) = TL_PORT_SUFFIXES
component_outputs(component::ThermodynamicPropertiesSensorTL) = count(component.measures)
evaluate!(residual, jacobian, ::ThermodynamicPropertiesSensorTL, view, point, mode) = nothing

@inline function component_outputs!(y, component::ThermodynamicPropertiesSensorTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    values = (
        tl_internal_energy(fluid, temperature_K, pressure_Pa).value,
        tl_density(fluid, temperature_K, pressure_Pa).value,
        tl_specific_heat(fluid, temperature_K, pressure_Pa).value,
    )
    output = 0
    for k in 1:3
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

"""
    TransportPropertiesSensorTL(; dynamic_viscosity=true, kinematic_viscosity=false, thermal_conductivity=false,
        prandtl_number=false)

포트 A의 (T_A, p_A)에서 수송 물성을 잰다 (가장 가까운 값 연장). 유량은 0이다. 켠 출력만 이 순서로 낸다:
점성 계수 μ [Pa·s], 동점성 계수 ν [m²/s] (혼합물), 열전도도 k [W/(m·K)], 프란틀 수 Pr.
검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct TransportPropertiesSensorTL <: Component
    measures::NTuple{4, Bool}
    fluid::ThermalLiquidFluid
end

function TransportPropertiesSensorTL(; dynamic_viscosity=true, kinematic_viscosity=false,
        thermal_conductivity=false, prandtl_number=false)
    measures = (liquid_flag(dynamic_viscosity, :dynamic_viscosity),
        liquid_flag(kinematic_viscosity, :kinematic_viscosity),
        liquid_flag(thermal_conductivity, :thermal_conductivity), liquid_flag(prandtl_number, :prandtl_number))
    if !any(measures)
        throw(ArgumentError("TransportPropertiesSensorTL needs at least one measured property"))
    end
    return TransportPropertiesSensorTL(measures, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::TransportPropertiesSensorTL, port_parameters)
    return TransportPropertiesSensorTL(component.measures, port_parameters[1])
end

port_domains(::TransportPropertiesSensorTL) = TL_PORT
port_node_suffixes(::TransportPropertiesSensorTL) = TL_PORT_SUFFIXES
component_outputs(component::TransportPropertiesSensorTL) = count(component.measures)
evaluate!(residual, jacobian, ::TransportPropertiesSensorTL, view, point, mode) = nothing

@inline function component_outputs!(y, component::TransportPropertiesSensorTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    values = (
        tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value,
        tl_kinematic_viscosity(fluid, temperature_K, pressure_Pa).value,
        tl_conductivity(fluid, temperature_K, pressure_Pa).value,
        tl_prandtl(fluid, temperature_K, pressure_Pa).value,
    )
    output = 0
    for k in 1:4
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end
