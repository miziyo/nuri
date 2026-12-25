# 기체의 압력·유량 원천과 유량, Mach 수, 압력·온도, 열역학 물성, 수송 물성 센서를 정의한다.

"""
    isentropic_entropy_difference(gas, T_1, p_1, T_2, p_2)

등엔트로피 식 c_p ln* T₁ − Z R ln* p₁ = c_p ln* T₂ − Z R ln* p₂의 잔차에 T_atm/c_p를 곱한 값 [K]이다
(행 단위를 온도로 맞춘다).
"""
@inline function isentropic_entropy_difference(gas, T_1, p_1, T_2, p_2)
    difference = gas_entropy(gas, T_1, p_1) - gas_entropy(gas, T_2, p_2)
    return difference * gas.atmospheric_temperature_K / gas_enthalpy_scale(gas)
end

"""
    gas_source_power(gas, area_a_m2, area_b_m2, variables)

등엔트로피 원천의 일률 P [W]와 등엔트로피 식 두 개 [K]를 반환한다.
variables는 (p_A, T_A, p_B, T_B, ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB, T_inA, T_inB) 순서의 이중수다.
- c_p ln T_inA − Z R ln p_A = c_p ln T_outB − Z R ln p_B (B로 나가는 기체를 A의 압력까지 등엔트로피로 되돌린 온도),
- c_p ln T_outA − Z R ln p_A = c_p ln T_inB − Z R ln p_B,
- ht_inA = h(T_inA) + (ṁ/(S_A ρ(T_inA, p_A)))²/2, ht_inB = h(T_inB) + (ṁ/(S_B ρ(T_inB, p_B)))²/2,
- P = ṁ (ht_I − ht_inA) (ṁ > 0), −ṁ (ht_I − ht_inB) (ṁ < 0), 0 (ṁ = 0).
P는 ṁ = 0에서 기울기가 끊긴다 (Simscape도 사건 없이 가른다).
"""
@inline function gas_source_power(gas, area_a_m2, area_b_m2, variables)
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    inner_total_enthalpy = variables[8]
    outlet_temperature_a = variables[9]
    outlet_temperature_b = variables[10]
    inlet_temperature_a = variables[11]
    inlet_temperature_b = variables[12]
    entropy_equation_a = isentropic_entropy_difference(gas, inlet_temperature_a, pressure_a, outlet_temperature_b,
        pressure_b)
    entropy_equation_b = isentropic_entropy_difference(gas, outlet_temperature_a, pressure_a, inlet_temperature_b,
        pressure_b)
    if mass_flow > 0
        inlet_velocity = mass_flow / (area_a_m2 * gas_density(gas, inlet_temperature_a, pressure_a))
        inlet_total_enthalpy = gas_enthalpy(gas, inlet_temperature_a, pressure_a) + inlet_velocity^2 / 2
        power = mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    elseif mass_flow < 0
        inlet_velocity = mass_flow / (area_b_m2 * gas_density(gas, inlet_temperature_b, pressure_b))
        inlet_total_enthalpy = gas_enthalpy(gas, inlet_temperature_b, pressure_b) + inlet_velocity^2 / 2
        power = -mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    else
        power = zero(mass_flow)
    end
    return power, entropy_equation_a, entropy_equation_b
end

# 원천 (내부 미지수 [ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB, (T_inA, T_inB)])의 시작값과 Newton 보정량 한도.
function gas_source_start(gas::GasProperties, isentropic)
    values = gas_two_port_start(gas)
    if isentropic
        append!(values, (gas.atmospheric_temperature_K, gas.atmospheric_temperature_K))
    end
    return values
end

@inline function limit_gas_source_step!(step, gas, view, isentropic)
    limit_gas_two_port_step!(step, gas, view)
    if isentropic
        clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, view.internals[8], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    evaluate_gas_source!(residual, jacobian, component, view, point, source_equation)

원천의 공통 식을 조립한다. source_equation(variables)는 식 1 (압력 차 또는 유량)의 이중수를 반환한다.
식 2: Φ_A + Φ_B + P = 0, 식 3~6: 두 포트의 대류, 식 7, 8: 등엔트로피 식 (`:isentropic`일 때).
"""
@inline function evaluate_gas_source!(residual, jacobian, component, view, point, source_equation)
    gas = component.gas
    add_gas_two_port_flows!(residual, jacobian, view, point)
    if component.isentropic
        columns = gas_local_columns(view, Val(4), Val(8))
        variables = seed_duals(gas_local_values(point, view, Val(4), Val(8)))
        power, entropy_a, entropy_b = gas_source_power(gas, component.area_a_m2, component.area_b_m2, variables)
        balance_equation = variables[6] + variables[7] + power
        energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_a_m2,
            component.area_b_m2, variables)
        stamp_dual_rows!(residual, jacobian, view.internals, columns,
            (source_equation(variables), balance_equation, energy_a, energy_b, outlet_a, outlet_b, entropy_a,
                entropy_b))
    else
        columns = gas_local_columns(view, Val(4), Val(6))
        variables = seed_duals(gas_local_values(point, view, Val(4), Val(6)))
        balance_equation = variables[6] + variables[7]
        energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_a_m2,
            component.area_b_m2, variables)
        stamp_dual_rows!(residual, jacobian, view.internals, columns,
            (source_equation(variables), balance_equation, energy_a, energy_b, outlet_a, outlet_b))
    end
    return nothing
end

"""
    PressureSourceG(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)

포트 사이 압력 차 p_B − p_A = Δp를 정한다. `:constant`는 pressure_differential_Pa, `:controlled`는 입력 u [Pa]다.
A로 들어가는 질량 유량 ṁ은 B에서 나간다. 에너지 균형은 Φ_A + Φ_B + P = 0이다.
`:isentropic`이면 P는 `gas_source_power`의 등엔트로피 일률, `:none`이면 P = 0이다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, (5) T_outA, (6) T_outB, 등엔트로피이면 (7) T_inA, (8) T_inB.
"""
struct PressureSourceG <: Component
    controlled::Bool
    pressure_differential_Pa::Float64
    isentropic::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
end

function PressureSourceG(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    pressure_differential_Pa = liquid_parameter(pressure_differential_Pa, :pressure_differential_Pa)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    return PressureSourceG(source_type === :controlled, pressure_differential_Pa, power_spec === :isentropic,
        area_A_m2, area_B_m2, DEFAULT_GAS)
end

function with_domain_parameters(component::PressureSourceG, port_parameters)
    return PressureSourceG(component.controlled, component.pressure_differential_Pa, component.isentropic,
        component.area_a_m2, component.area_b_m2, port_parameters[1])
end

port_domains(::PressureSourceG) = GAS_TWO_PORTS
port_node_suffixes(::PressureSourceG) = GAS_TWO_PORT_SUFFIXES
component_internals(component::PressureSourceG) = component.isentropic ? 8 : 6
component_inputs(component::PressureSourceG) = component.controlled ? 1 : 0
is_linear(::PressureSourceG) = false
initial_internals(component::PressureSourceG) = gas_source_start(component.gas, component.isentropic)
limit_newton_step!(component::PressureSourceG, view, p, step) =
    limit_gas_source_step!(step, component.gas, view, component.isentropic)

@inline function evaluate!(residual, jacobian, component::PressureSourceG, view, point, mode)
    if component.controlled
        differential_Pa = input(point, view, 1)
    else
        differential_Pa = component.pressure_differential_Pa
    end
    # 식 1: p_B − p_A − Δp = 0.
    source_equation(variables) = variables[3] - variables[1] - differential_Pa
    evaluate_gas_source!(residual, jacobian, component, view, point, source_equation)
    return nothing
end

"""
    FlowRateSourceG(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        volumetric_flow_conditions=:standard, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)

포트 A에서 부품으로 들어가 B로 나가는 질량 유량 ṁ을 정한다. `:mass`는 ṁ = 지정값 [kg/s]다.
`:volumetric`은 부피 유량 V [m³/s]로 ṁ = V ρ다. 표준 조건 (`:standard`)은 ρ = ρ(T_std, p_std),
실제 조건 (`:actual`)은 V ≥ 0이면 ρ(T_outB, p_B), V < 0이면 ρ(T_outA, p_A)다 (나가는 쪽 밀도).
`:constant`는 매개변수, `:controlled`는 입력 u를 쓴다. 에너지 균형과 일률은 `PressureSourceG`와 같다.
"""
struct FlowRateSourceG <: Component
    controlled::Bool
    volumetric::Bool
    actual_conditions::Bool
    flow_value::Float64
    standard_density_kg_m3::Float64
    standard_pressure_Pa::Float64
    standard_temperature_K::Float64
    isentropic::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
end

function FlowRateSourceG(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        volumetric_flow_conditions=:standard, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    flow_type = liquid_choice(flow_type, :flow_type, (:mass, :volumetric))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    volumetric_flow_m3_s = liquid_parameter(volumetric_flow_m3_s, :volumetric_flow_m3_s)
    volumetric_flow_conditions = liquid_choice(volumetric_flow_conditions, :volumetric_flow_conditions,
        (:standard, :actual))
    standard_pressure_Pa = positive_liquid_parameter(standard_pressure_Pa, :standard_pressure_Pa)
    standard_temperature_K = positive_liquid_parameter(standard_temperature_K, :standard_temperature_K)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    volumetric = flow_type === :volumetric
    flow_value = volumetric ? volumetric_flow_m3_s : mass_flow_kg_s
    return FlowRateSourceG(source_type === :controlled, volumetric, volumetric_flow_conditions === :actual,
        flow_value, 0.0, standard_pressure_Pa, standard_temperature_K, power_spec === :isentropic, area_A_m2,
        area_B_m2, DEFAULT_GAS)
end

# 표준 밀도는 연결 묶음의 물성으로 다시 계산한다.
function with_domain_parameters(component::FlowRateSourceG, port_parameters)
    gas = port_parameters[1]
    standard_density = gas_density(gas, component.standard_temperature_K, component.standard_pressure_Pa)
    return FlowRateSourceG(component.controlled, component.volumetric, component.actual_conditions,
        component.flow_value, standard_density, component.standard_pressure_Pa, component.standard_temperature_K,
        component.isentropic, component.area_a_m2, component.area_b_m2, gas)
end

port_domains(::FlowRateSourceG) = GAS_TWO_PORTS
port_node_suffixes(::FlowRateSourceG) = GAS_TWO_PORT_SUFFIXES
component_internals(component::FlowRateSourceG) = component.isentropic ? 8 : 6
component_inputs(component::FlowRateSourceG) = component.controlled ? 1 : 0
is_linear(::FlowRateSourceG) = false
initial_internals(component::FlowRateSourceG) = gas_source_start(component.gas, component.isentropic)
limit_newton_step!(component::FlowRateSourceG, view, p, step) =
    limit_gas_source_step!(step, component.gas, view, component.isentropic)

@inline function evaluate!(residual, jacobian, component::FlowRateSourceG, view, point, mode)
    gas = component.gas
    if component.controlled
        flow_value = input(point, view, 1)
    else
        flow_value = component.flow_value
    end
    # 식 1: ṁ − 지정 유량 = 0 (부피 유량은 ṁ − V ρ = 0).
    function source_equation(variables)
        mass_flow = variables[5]
        if !component.volumetric
            return mass_flow - flow_value
        end
        if !component.actual_conditions
            return mass_flow - flow_value * component.standard_density_kg_m3
        end
        if flow_value >= 0
            outlet_density = gas_density(gas, variables[10], variables[3])
        else
            outlet_density = gas_density(gas, variables[9], variables[1])
        end
        return mass_flow - flow_value * outlet_density
    end
    evaluate_gas_source!(residual, jacobian, component, view, point, source_equation)
    return nothing
end

"""
    FlowRateSensorG(; mass_flow=true, volumetric_flow=false, energy_flow=true, volumetric_flow_conditions=:actual,
        standard_pressure_Pa=101325, standard_temperature_K=293.15)

p_A = p_B, T_A = T_B를 유지하며 A에서 B로 흐르는 질량 유량 ṁ과 에너지 유량 Φ (내부 미지수)를 잰다.
켠 출력만 이 순서로 낸다: ṁ [kg/s], ṁ/ρ [m³/s], Φ [W]. ρ는 실제 조건 ρ(T_A, p_A) 또는
표준 조건 ρ(T_std, p_std)다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct FlowRateSensorG <: Component
    measures::NTuple{3, Bool}
    actual_conditions::Bool
    standard_pressure_Pa::Float64
    standard_temperature_K::Float64
    gas::GasProperties
end

function FlowRateSensorG(; mass_flow=true, volumetric_flow=false, energy_flow=true,
        volumetric_flow_conditions=:actual, standard_pressure_Pa=101325, standard_temperature_K=293.15)
    measures = (liquid_flag(mass_flow, :mass_flow), liquid_flag(volumetric_flow, :volumetric_flow),
        liquid_flag(energy_flow, :energy_flow))
    if !any(measures)
        throw(ArgumentError("FlowRateSensorG needs at least one measured flow"))
    end
    volumetric_flow_conditions = liquid_choice(volumetric_flow_conditions, :volumetric_flow_conditions,
        (:standard, :actual))
    standard_pressure_Pa = positive_liquid_parameter(standard_pressure_Pa, :standard_pressure_Pa)
    standard_temperature_K = positive_liquid_parameter(standard_temperature_K, :standard_temperature_K)
    return FlowRateSensorG(measures, volumetric_flow_conditions === :actual, standard_pressure_Pa,
        standard_temperature_K, DEFAULT_GAS)
end

function with_domain_parameters(component::FlowRateSensorG, port_parameters)
    return FlowRateSensorG(component.measures, component.actual_conditions, component.standard_pressure_Pa,
        component.standard_temperature_K, port_parameters[1])
end

port_domains(::FlowRateSensorG) = GAS_TWO_PORTS
port_node_suffixes(::FlowRateSensorG) = GAS_TWO_PORT_SUFFIXES
component_internals(::FlowRateSensorG) = 2
component_outputs(component::FlowRateSensorG) = count(component.measures)

"""
    evaluate_gas_through_sensor!(residual, jacobian, view, point)

유량을 재는 센서의 공통 식이다. 내부 미지수 (1) ṁ, (2) Φ가 A에서 B로 지나간다. p_A = p_B, T_A = T_B다.
"""
@inline function evaluate_gas_through_sensor!(residual, jacobian, view, point)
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

evaluate!(residual, jacobian, ::FlowRateSensorG, view, point, mode) =
    evaluate_gas_through_sensor!(residual, jacobian, view, point)

@inline function component_outputs!(y, component::FlowRateSensorG, view, point, mode)
    gas = component.gas
    mass_flow_kg_s = internal(point, view, 1)
    if component.actual_conditions
        density = gas_density(gas, across(point, view, 2), across(point, view, 1))
    else
        density = gas_density(gas, component.standard_temperature_K, component.standard_pressure_Pa)
    end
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
    MachNumberSensorG(; area_m2=0.01)

p_A = p_B, T_A = T_B를 유지하며 A에서 B로 흐르는 질량 유량 ṁ과 에너지 유량 Φ (내부 미지수)가 지나간다.
출력은 Mach = min(|ṁ|/(ρ a S), 1)이다 (ρ = ρ(T_A, p_A), a = a(T_A), S는 흐름 단면적). 검사: S > 0.
"""
struct MachNumberSensorG <: Component
    area_m2::Float64
    gas::GasProperties
end

MachNumberSensorG(; area_m2=0.01) = MachNumberSensorG(positive_liquid_parameter(area_m2, :area_m2), DEFAULT_GAS)

function with_domain_parameters(component::MachNumberSensorG, port_parameters)
    return MachNumberSensorG(component.area_m2, port_parameters[1])
end

port_domains(::MachNumberSensorG) = GAS_TWO_PORTS
port_node_suffixes(::MachNumberSensorG) = GAS_TWO_PORT_SUFFIXES
component_internals(::MachNumberSensorG) = 2
component_outputs(::MachNumberSensorG) = 1

evaluate!(residual, jacobian, ::MachNumberSensorG, view, point, mode) =
    evaluate_gas_through_sensor!(residual, jacobian, view, point)

@inline function component_outputs!(y, component::MachNumberSensorG, view, point, mode)
    gas = component.gas
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    density = gas_density(gas, temperature_K, pressure_Pa)
    sound_speed = gas_sound_speed(gas, temperature_K, pressure_Pa)
    mach = abs(internal(point, view, 1)) / (density * sound_speed * component.area_m2)
    y[view.outputs[1]] = min(mach, 1.0)
    return nothing
end

"""
    PressureTemperatureSensorG(; reference=:absolute, pressure=true, pressure_spec=:absolute, temperature=false)

유량은 0이다. `reference = :difference`이면 포트 A, B로 압력 p_A − p_B와 온도 T_A − T_B를 잰다.
`:absolute`이면 포트 A 하나로 압력 p_A (`pressure_spec = :absolute`) 또는 p_A − p_atm (`:gauge`)과
온도 T_A를 잰다. 켠 출력만 (압력 [Pa], 온도 [K]) 순서로 낸다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct PressureTemperatureSensorG <: Component
    difference::Bool
    gauge::Bool
    pressure::Bool
    temperature::Bool
    gas::GasProperties
end

function PressureTemperatureSensorG(; reference=:absolute, pressure=true, pressure_spec=:absolute,
        temperature=false)
    reference = liquid_choice(reference, :reference, (:absolute, :difference))
    pressure = liquid_flag(pressure, :pressure)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:absolute, :gauge))
    temperature = liquid_flag(temperature, :temperature)
    if !pressure && !temperature
        throw(ArgumentError("PressureTemperatureSensorG needs pressure or temperature"))
    end
    return PressureTemperatureSensorG(reference === :difference, pressure_spec === :gauge, pressure, temperature,
        DEFAULT_GAS)
end

function with_domain_parameters(component::PressureTemperatureSensorG, port_parameters)
    return PressureTemperatureSensorG(component.difference, component.gauge, component.pressure,
        component.temperature, port_parameters[1])
end

port_domains(component::PressureTemperatureSensorG) = component.difference ? GAS_TWO_PORTS : GAS_PORT
port_node_suffixes(component::PressureTemperatureSensorG) =
    component.difference ? GAS_TWO_PORT_SUFFIXES : GAS_PORT_SUFFIXES
component_outputs(component::PressureTemperatureSensorG) = Int(component.pressure) + Int(component.temperature)
evaluate!(residual, jacobian, ::PressureTemperatureSensorG, view, point, mode) = nothing

@inline function component_outputs!(y, component::PressureTemperatureSensorG, view, point, mode)
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    if component.difference
        pressure_Pa -= across(point, view, 3)
        temperature_K -= across(point, view, 4)
    elseif component.gauge
        pressure_Pa -= component.gas.atmospheric_pressure_Pa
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
    ThermodynamicPropertiesSensorG(; enthalpy=false, density=true, specific_heat=false, entropy=false,
        reference_entropy_J_kgK=3863.5, reference_pressure_Pa=101325, reference_temperature_K=293.15)

포트 A의 (T_A, p_A)에서 물성을 잰다. 유량은 0이다. 켠 출력만 이 순서로 낸다:
비엔탈피 h [J/kg], 밀도 ρ [kg/m³], 정압 비열 c_p [J/(kg·K)], 비엔트로피 s [J/(kg·K)].
s = s_std + (c_p ln* T − Z R ln* p) − (c_p ln T_std − Z R ln p_std)다 (기준점에서 s = s_std).
검사: 출력이 하나 이상 켜져 있어야 한다. 기준 압력과 온도 > 0.
"""
struct ThermodynamicPropertiesSensorG <: Component
    measures::NTuple{4, Bool}
    reference_entropy_J_kgK::Float64
    reference_pressure_Pa::Float64
    reference_temperature_K::Float64
    gas::GasProperties
end

function ThermodynamicPropertiesSensorG(; enthalpy=false, density=true, specific_heat=false, entropy=false,
        reference_entropy_J_kgK=3863.5, reference_pressure_Pa=101325, reference_temperature_K=293.15)
    measures = (liquid_flag(enthalpy, :enthalpy), liquid_flag(density, :density),
        liquid_flag(specific_heat, :specific_heat), liquid_flag(entropy, :entropy))
    if !any(measures)
        throw(ArgumentError("ThermodynamicPropertiesSensorG needs at least one measured property"))
    end
    reference_entropy_J_kgK = liquid_parameter(reference_entropy_J_kgK, :reference_entropy_J_kgK)
    reference_pressure_Pa = positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa)
    reference_temperature_K = positive_liquid_parameter(reference_temperature_K, :reference_temperature_K)
    return ThermodynamicPropertiesSensorG(measures, reference_entropy_J_kgK, reference_pressure_Pa,
        reference_temperature_K, DEFAULT_GAS)
end

function with_domain_parameters(component::ThermodynamicPropertiesSensorG, port_parameters)
    return ThermodynamicPropertiesSensorG(component.measures, component.reference_entropy_J_kgK,
        component.reference_pressure_Pa, component.reference_temperature_K, port_parameters[1])
end

port_domains(::ThermodynamicPropertiesSensorG) = GAS_PORT
port_node_suffixes(::ThermodynamicPropertiesSensorG) = GAS_PORT_SUFFIXES
component_outputs(component::ThermodynamicPropertiesSensorG) = count(component.measures)
evaluate!(residual, jacobian, ::ThermodynamicPropertiesSensorG, view, point, mode) = nothing

@inline function component_outputs!(y, component::ThermodynamicPropertiesSensorG, view, point, mode)
    gas = component.gas
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    entropy_offset = component.reference_entropy_J_kgK -
        gas_entropy(gas, component.reference_temperature_K, component.reference_pressure_Pa)
    values = (
        gas_enthalpy(gas, temperature_K, pressure_Pa),
        gas_density(gas, temperature_K, pressure_Pa),
        gas_specific_heat(gas, temperature_K, pressure_Pa),
        entropy_offset + gas_entropy(gas, temperature_K, pressure_Pa),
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

"""
    TransportPropertiesSensorG(; dynamic_viscosity=true, kinematic_viscosity=false, thermal_conductivity=false,
        prandtl_number=false)

포트 A의 (T_A, p_A)에서 수송 물성을 잰다. 유량은 0이다. 켠 출력만 이 순서로 낸다:
점성 계수 μ [Pa·s], 동점성 계수 ν = μ/ρ [m²/s], 열전도도 k [W/(m·K)], 프란틀 수 Pr = c_p μ/k.
검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct TransportPropertiesSensorG <: Component
    measures::NTuple{4, Bool}
    gas::GasProperties
end

function TransportPropertiesSensorG(; dynamic_viscosity=true, kinematic_viscosity=false,
        thermal_conductivity=false, prandtl_number=false)
    measures = (liquid_flag(dynamic_viscosity, :dynamic_viscosity),
        liquid_flag(kinematic_viscosity, :kinematic_viscosity),
        liquid_flag(thermal_conductivity, :thermal_conductivity), liquid_flag(prandtl_number, :prandtl_number))
    if !any(measures)
        throw(ArgumentError("TransportPropertiesSensorG needs at least one measured property"))
    end
    return TransportPropertiesSensorG(measures, DEFAULT_GAS)
end

function with_domain_parameters(component::TransportPropertiesSensorG, port_parameters)
    return TransportPropertiesSensorG(component.measures, port_parameters[1])
end

port_domains(::TransportPropertiesSensorG) = GAS_PORT
port_node_suffixes(::TransportPropertiesSensorG) = GAS_PORT_SUFFIXES
component_outputs(component::TransportPropertiesSensorG) = count(component.measures)
evaluate!(residual, jacobian, ::TransportPropertiesSensorG, view, point, mode) = nothing

@inline function component_outputs!(y, component::TransportPropertiesSensorG, view, point, mode)
    gas = component.gas
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    viscosity = gas_dynamic_viscosity(gas, temperature_K, pressure_Pa)
    conductivity = gas_conductivity(gas, temperature_K, pressure_Pa)
    values = (
        viscosity,
        viscosity / gas_density(gas, temperature_K, pressure_Pa),
        conductivity,
        gas_prandtl(gas, temperature_K, pressure_Pa),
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
