# 다른 풀이기 (예: 3D 유동)가 푸는 부품의 자리. 회로에는 압력 강하와 물이 받는 열만 보인다.

"""
    ExternalPartRamp

시간에 따라 풀 때 부품이 쓰는 값이다 (`ramp_external_part!`). 열은 다른 풀이기가 저장하므로, 부품은 정한 온도의 액체를 내보낸다.
시각 t가 `start_s`에서 `end_s`로 갈 때 들어오는 온도의 짐작 T_준(t)와 나가는 온도 T_out(t)은 두 끝값을 잇는 직선이다.
- 나가는 온도: T_나감 = T_out(t) + b (T_A − T_준(t)). b = ∂T_out/∂T_A다.
- 액체가 받는 열: Q = ṁ c (T_나감 − T_A).
`volume_m3`은 부품 안 액체의 부피다. 다른 풀이기가 가진 열을 두 번 세지 않도록 작은 값을 준다.
"""
struct ExternalPartRamp
    start_s::Float64
    end_s::Float64
    inlet_temperatures_K::NTuple{2, Float64}
    outlet_temperatures_K::NTuple{2, Float64}
    outlet_slope::Float64
    specific_heat_J_kgK::Float64
    volume_m3::Float64
end

"""
    ExternalPartLaw

`ExternalPartTL`이 쓰는 값이다. 다른 풀이기의 결과로 바꿀 수 있다 (`set_external_part!`).
- 압력 강하: p_A − p_B = Δp₀ + R (ṁ − ṁ₀). R = ∂Δp/∂ṁ [Pa·s/kg]다.
- 액체가 받는 열: Q = Q₀ + G (T_A − T₀). G = ∂Q/∂T_A [W/K]다.
- `ramp`가 있으면 열과 부피는 `ExternalPartRamp`의 값을 쓴다.
"""
mutable struct ExternalPartLaw
    pressure_drop_Pa::Float64
    resistance_Pa_s_kg::Float64
    mass_flow_kg_s::Float64
    heat_W::Float64
    heat_slope_W_K::Float64
    inlet_temperature_K::Float64
    ramp::Union{Nothing, ExternalPartRamp}
end

"""
    ExternalPartTL(; pressure_drop_Pa=1000, mass_flow_kg_s=0.1, resistance_Pa_s_kg=pressure_drop_Pa/mass_flow_kg_s, heat_W=0,
        heat_slope_W_K=0, inlet_temperature_K=293.15, volume_m3=1e-5, area_m2=1e-4, initial_pressure_Pa=101325, initial_temperature_K=293.15)

다른 풀이기가 푸는 부품을 1D 회로에 놓는 자리다. 포트 순서는 (A, A 에너지, B, B 에너지)이고, 흐름은 A에서 B로 간다.
압력 강하와 열의 식은 `ExternalPartLaw`다. 부품 안의 액체 (부피 V)는 압력 p_I와 온도 T_I가 상태다.
- p_A − p_I = Δp(ṁ_A)/2, p_I − p_B = Δp(−ṁ_B)/2,
- 질량과 에너지: `chamber_rates`에 Σṁ와 Φ_A + Φ_B + Q를 넣는다.
부피 V는 값이 변하는 동안의 빠르기만 정한다. 정상 상태의 답은 V와 관계없다. `area_m2`는 포트의 단면적이다.
출력: 질량 유량 (ṁ_A − ṁ_B)/2 [kg/s], T_A, T_B [K], p_A, p_B [Pa], Q [W].
검사: ṁ₀, R, V, S, 시작 압력과 온도 > 0.
"""
struct ExternalPartTL <: Component
    law::ExternalPartLaw
    volume_m3::Float64
    area_m2::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function ExternalPartTL(; pressure_drop_Pa=1000, mass_flow_kg_s=0.1, resistance_Pa_s_kg=pressure_drop_Pa / mass_flow_kg_s, heat_W=0,
        heat_slope_W_K=0, inlet_temperature_K=293.15, volume_m3=1e-5, area_m2=1e-4, initial_pressure_Pa=101325,
        initial_temperature_K=293.15)
    law = ExternalPartLaw(0.0, 1.0, 1.0, 0.0, 0.0, 293.15, nothing)
    update_external_law!(law; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W, heat_slope_W_K, inlet_temperature_K)
    return ExternalPartTL(law, positive_liquid_parameter(volume_m3, :volume_m3), positive_liquid_parameter(area_m2, :area_m2),
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_THERMAL_LIQUID)
end

function update_external_law!(law::ExternalPartLaw; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W, heat_slope_W_K,
        inlet_temperature_K)
    # 모든 값을 검사한 뒤에 바꾼다.
    values = (liquid_parameter(pressure_drop_Pa, :pressure_drop_Pa), positive_liquid_parameter(resistance_Pa_s_kg, :resistance_Pa_s_kg),
        positive_liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s), liquid_parameter(heat_W, :heat_W),
        liquid_parameter(heat_slope_W_K, :heat_slope_W_K), positive_liquid_parameter(inlet_temperature_K, :inlet_temperature_K))
    law.pressure_drop_Pa, law.resistance_Pa_s_kg, law.mass_flow_kg_s, law.heat_W, law.heat_slope_W_K, law.inlet_temperature_K = values
    law.ramp = nothing
    return law
end

"""
    set_external_part!(component::ExternalPartTL; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W, heat_slope_W_K,
        inlet_temperature_K) -> component

부품의 압력 강하와 열의 식을 바꾼다. `ramp_external_part!`로 준 값은 지운다. 회로를 이미 만들었으면 `external_parts`로 찾은 부품을 준다.
"""
function set_external_part!(component::ExternalPartTL; keywords...)
    update_external_law!(component.law; keywords...)
    return component
end

"""
    ramp_external_part!(component::ExternalPartTL; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, start_s, end_s, inlet_temperatures_K,
        outlet_temperatures_K, outlet_slope, specific_heat_J_kgK, volume_m3) -> component

`start_s`부터 `end_s`까지의 압력 강하와 나가는 온도를 정한다. 뜻은 `ExternalPartLaw`와 `ExternalPartRamp`에 있다.
"""
function ramp_external_part!(component::ExternalPartTL; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, start_s, end_s, inlet_temperatures_K,
        outlet_temperatures_K, outlet_slope, specific_heat_J_kgK, volume_m3)
    if end_s <= start_s
        throw(ArgumentError("ExternalPartTL end_s must be after start_s, got $(start_s) and $(end_s)"))
    end
    pair(values, name) = (positive_liquid_parameter(values[1], name), positive_liquid_parameter(values[2], name))
    ramp = ExternalPartRamp(start_s, end_s, pair(inlet_temperatures_K, :inlet_temperatures_K), pair(outlet_temperatures_K, :outlet_temperatures_K),
        liquid_parameter(outlet_slope, :outlet_slope), positive_liquid_parameter(specific_heat_J_kgK, :specific_heat_J_kgK),
        positive_liquid_parameter(volume_m3, :volume_m3))
    law = component.law
    update_external_law!(law; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W=law.heat_W, heat_slope_W_K=law.heat_slope_W_K,
        inlet_temperature_K=law.inlet_temperature_K)
    law.ramp = ramp
    return component
end

"""
    external_parts(block::NetworkBlock) -> Vector{Pair{String, ExternalPartTL}}

회로 안의 `ExternalPartTL`과 이름. 여기서 얻은 부품을 `set_external_part!`으로 바꾸면 회로의 다음 풀이에 쓰인다.
"""
external_parts(block) = Pair{String, ExternalPartTL}[name => component
    for (name, component) in zip(block.names, block.components) if component isa ExternalPartTL]

function with_domain_parameters(component::ExternalPartTL, port_parameters)
    fluid = port_parameters[1]
    if component.initial_pressure_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("ExternalPartTL initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return ExternalPartTL(component.law, component.volume_m3, component.area_m2, component.initial_pressure_Pa,
        component.initial_temperature_K, fluid)
end

port_domains(::ExternalPartTL) = TL_TWO_PORTS
port_node_suffixes(::ExternalPartTL) = TL_TWO_PORT_SUFFIXES
component_states(::ExternalPartTL) = 2
component_internals(::ExternalPartTL) = 6
component_outputs(::ExternalPartTL) = 6
has_state_dependent_coefficients(::ExternalPartTL) = true
is_linear(::ExternalPartTL) = false
initial_states(component::ExternalPartTL) = [component.initial_pressure_Pa, component.initial_temperature_K]

# 내부 미지수: 포트마다 (ṁ, Φ, T_c)
function initial_internals(component::ExternalPartTL)
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K]
end

function limit_newton_step!(::ExternalPartTL, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    for offset in (3, 6)
        clip_newton_step!(step, view.internals[offset], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ExternalPartTL, view, point, mode)
    fluid = component.fluid
    law = component.law
    pressure_Pa = state(point, view, 1)
    inner_energy_J_kg = tl_internal_energy(fluid, state(point, view, 2), pressure_Pa).value
    conductance = port_conductance(fluid, component.area_m2)
    columns = view.internals
    for k in 1:2
        flow_column, energy_column, temperature_column = columns[3k - 2], columns[3k - 1], columns[3k]
        mass_flow_kg_s = point.z[flow_column]
        energy_flow_W = point.z[energy_column]
        add_flow!(residual, view, 2k - 1, mass_flow_kg_s)
        add_flow!(residual, view, 2k, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, 2k - 1), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, 2k), energy_column, 1.0)

        # 포트 A: p_A − p_I − Δp(ṁ_A)/2 = 0, 포트 B: p_B − p_I + Δp(−ṁ_B)/2 = 0
        direction = k == 1 ? 1.0 : -1.0
        half_drop_Pa = (law.pressure_drop_Pa + law.resistance_Pa_s_kg * (direction * mass_flow_kg_s - law.mass_flow_kg_s)) / 2
        residual[flow_column] += across(point, view, 2k - 1) - pressure_Pa - direction * half_drop_Pa
        add_jacobian!(jacobian, flow_column, port_node(view, 2k - 1), 1.0)
        add_jacobian!(jacobian, flow_column, flow_column, -law.resistance_Pa_s_kg / 2)

        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0, mass_flow_kg_s,
            energy_flow_W, point.z[temperature_column], inner_energy_J_kg, energy_column, temperature_column, 2k - 1, 2k)
    end
    return nothing
end

external_part_heat(law::ExternalPartLaw, view, point) = external_part_heat(law.ramp, law, view, point)
external_part_heat(::Nothing, law::ExternalPartLaw, view, point) =
    law.heat_W + law.heat_slope_W_K * (across(point, view, 2) - law.inlet_temperature_K)

function external_part_heat(ramp::ExternalPartRamp, law::ExternalPartLaw, view, point)
    share = (point.t - ramp.start_s) / (ramp.end_s - ramp.start_s)
    between(values) = values[1] + share * (values[2] - values[1])
    inlet_K = across(point, view, 2)
    outlet_K = between(ramp.outlet_temperatures_K) + ramp.outlet_slope * (inlet_K - between(ramp.inlet_temperatures_K))
    mass_flow_kg_s = (internal(point, view, 1) - internal(point, view, 4)) / 2
    return mass_flow_kg_s * ramp.specific_heat_J_kgK * (outlet_K - inlet_K)
end

external_part_volume(component::ExternalPartTL) = component.law.ramp === nothing ? component.volume_m3 : component.law.ramp.volume_m3

@inline function state_derivatives!(dx, component::ExternalPartTL, view, point, mode)
    mass_inflow_kg_s = internal(point, view, 1) + internal(point, view, 4)
    energy_inflow_W = internal(point, view, 2) + internal(point, view, 5) + external_part_heat(component.law, view, point)
    pressure_rate, temperature_rate = chamber_rates(component.fluid, external_part_volume(component), state(point, view, 1),
        state(point, view, 2), mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

@inline function component_outputs!(y, component::ExternalPartTL, view, point, mode)
    y[view.outputs[1]] = (internal(point, view, 1) - internal(point, view, 4)) / 2
    y[view.outputs[2]] = across(point, view, 2)
    y[view.outputs[3]] = across(point, view, 4)
    y[view.outputs[4]] = across(point, view, 1)
    y[view.outputs[5]] = across(point, view, 3)
    y[view.outputs[6]] = external_part_heat(component.law, view, point)
    return nothing
end
