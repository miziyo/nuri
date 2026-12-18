# 온도식 팽창 밸브: Thermostatic Expansion Valve (2P).
# 감지 구 (bulb)의 포화 압력과 증발기 출구 압력의 차이로 유효 면적을 정한다.
# 식은 Simscape 문서 식이고, 값은 PC의 Simscape R2026a (물)와 맞춘다 (docs/reports/410-flow-dividers.md).

"""
    ThermostaticExpansionValveSettings

온도식 팽창 밸브의 공칭 설정이다 (유체 물성과 무관한 입력 값).
Q는 증발기 열전달 [W], ṁ은 질량 유량 [kg/s], p는 압력 [Pa], T는 온도 [K], ΔT는 온도 차 [K]다.
"""
struct ThermostaticExpansionValveSettings
    capacity_spec::Symbol
    nominal_heat_W::Float64
    maximum_heat_W::Float64
    nominal_mass_flow_kg_s::Float64
    maximum_mass_flow_kg_s::Float64
    pressure_spec::Symbol
    condenser_pressure_Pa::Float64
    evaporator_pressure_Pa::Float64
    condensing_temperature_K::Float64
    evaporating_temperature_K::Float64
    subcooling_K::Float64
    nominal_superheat_K::Float64
    static_superheat_K::Float64
    leakage_fraction::Float64
end

"""
    ThermostaticExpansionValve2P(settings, bulb_dynamics, time_constant_s, initial_bulb_temperature_K,
        area_m2, laminar_pressure_ratio, fluid)

2상 유체 온도식 팽창 밸브 (Thermostatic Expansion Valve (2P))다. 포트 순서는 (A, B, S)다.
A는 응축기 쪽 입구, B는 증발기 쪽 출구, S는 감지 구 포트다. S에는 흐름이 없다.

- 감지 온도 T_S = T(ũ_S, p_S)다. 감지 구 동역학이 있으면 상태 T_b가 dT_b/dt = (T_S − T_b)/τ를 따른다.
  아니면 T_b = T_S다.
- 감지 구 압력 p_bulb = p_sat(T_b)다 (같은 유체의 포화 압력).
- 유효 면적 S_eff = β ((p_bulb − p_B) − Δp_s)를 [S_leak, S_max]로 자른다.
  Δp_s = p_sat(T_evap + ΔT_s) − p_evap, Δp_n = p_sat(T_evap + ΔT_n) − p_evap, β = S_nom/(Δp_n − Δp_s).
- 질량 유량 ṁ = S_eff √(2/v_in) Δp/(Δp² + Δp_lam²)^¼, Δp = p_A − p_B,
  Δp_lam = (p_A + p_B)/2 (1 − B_lam), v_in은 풍상 절점의 비체적이다.
- 에너지는 보존된다 (Φ_A + Φ_B = 0, 두 포트는 같은 ht_I).

내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I. 출력: 열림 비율 S_eff/S_max.
"""
struct ThermostaticExpansionValve2P <: Component
    settings::ThermostaticExpansionValveSettings
    bulb_dynamics::Bool
    time_constant_s::Float64
    initial_bulb_temperature_K::Float64
    area_m2::Float64
    laminar_pressure_ratio::Float64
    fluid::TwoPhaseFluid
    nominal_area_m2::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    static_drop_Pa::Float64
    area_gain_m2_Pa::Float64
end

"""
    ThermostaticExpansionValve2P(; capacity_spec=:heat_transfer, nominal_heat_W=15e3, maximum_heat_W=20e3,
        nominal_mass_flow_kg_s=0.005, maximum_mass_flow_kg_s=0.008, pressure_spec=:pressure,
        condenser_pressure_Pa=1.5e6, evaporator_pressure_Pa=0.3e6, condensing_temperature_K=313.15,
        evaporating_temperature_K=273.15, subcooling_K=5, nominal_superheat_K=10, static_superheat_K=5,
        leakage_fraction=1e-6, bulb_dynamics=false, bulb_time_constant_s=20,
        initial_bulb_temperature_K=293.15, area_m2=0.01, laminar_pressure_ratio=0.999)

공칭 용량, 과열도, 운전 조건으로 매개변수화한 밸브를 만든다 (Simscape 기본 매개변수화).
- `capacity_spec`: `:heat_transfer`이면 Q_nom, Q_max, `:mass_flow`이면 ṁ_nom, ṁ_max를 쓴다.
- `pressure_spec`: `:pressure`이면 p_cond, p_evap를 주고 T_cond = T_sat(p_cond), T_evap = T_sat(p_evap)다.
  `:temperature`이면 T_cond, T_evap를 주고 p = p_sat(T)다.
- MOP 제한, 외부 압력 균형 포트 E, 표 매개변수화, 매끄럽게 하기는 옵션 목록에 있다.
검사: 용량, 압력, 온도, 면적 > 0, 최대 ≥ 공칭, ΔT_n > ΔT_s ≥ 0, 과냉 ≥ 0, 0 < 누설 비 < 1,
p_cond > p_evap, 0 < B_lam < 1, 동역학이면 τ > 0.
"""
function ThermostaticExpansionValve2P(; capacity_spec=:heat_transfer, nominal_heat_W=15e3, maximum_heat_W=20e3,
        nominal_mass_flow_kg_s=0.005, maximum_mass_flow_kg_s=0.008, pressure_spec=:pressure,
        condenser_pressure_Pa=1.5e6, evaporator_pressure_Pa=0.3e6, condensing_temperature_K=313.15,
        evaporating_temperature_K=273.15, subcooling_K=5, nominal_superheat_K=10, static_superheat_K=5,
        leakage_fraction=1e-6, bulb_dynamics=false, bulb_time_constant_s=20, initial_bulb_temperature_K=293.15,
        area_m2=0.01, laminar_pressure_ratio=0.999)
    capacity_spec = liquid_choice(capacity_spec, :capacity_spec, (:heat_transfer, :mass_flow))
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:pressure, :temperature))
    nominal_heat_W = positive_valve_parameter(nominal_heat_W, :nominal_heat_W)
    maximum_heat_W = positive_valve_parameter(maximum_heat_W, :maximum_heat_W)
    nominal_mass_flow_kg_s = positive_valve_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    maximum_mass_flow_kg_s = positive_valve_parameter(maximum_mass_flow_kg_s, :maximum_mass_flow_kg_s)
    if maximum_heat_W < nominal_heat_W || maximum_mass_flow_kg_s < nominal_mass_flow_kg_s
        throw(ArgumentError("maximum capacity must not be less than nominal capacity"))
    end
    condenser_pressure_Pa = positive_valve_parameter(condenser_pressure_Pa, :condenser_pressure_Pa)
    evaporator_pressure_Pa = positive_valve_parameter(evaporator_pressure_Pa, :evaporator_pressure_Pa)
    condensing_temperature_K = positive_valve_parameter(condensing_temperature_K, :condensing_temperature_K)
    evaporating_temperature_K = positive_valve_parameter(evaporating_temperature_K, :evaporating_temperature_K)
    if condenser_pressure_Pa <= evaporator_pressure_Pa || condensing_temperature_K <= evaporating_temperature_K
        throw(ArgumentError("condenser pressure and temperature must exceed evaporator values"))
    end
    subcooling_K = nonnegative_valve_parameter(subcooling_K, :subcooling_K)
    static_superheat_K = nonnegative_valve_parameter(static_superheat_K, :static_superheat_K)
    nominal_superheat_K = positive_valve_parameter(nominal_superheat_K, :nominal_superheat_K)
    if nominal_superheat_K <= static_superheat_K
        throw(ArgumentError("nominal_superheat_K must exceed static_superheat_K"))
    end
    leakage_fraction = positive_valve_parameter(leakage_fraction, :leakage_fraction)
    if leakage_fraction >= 1
        throw(ArgumentError("leakage_fraction must be less than 1"))
    end
    time_constant_s = positive_valve_parameter(bulb_time_constant_s, :bulb_time_constant_s)
    initial_bulb_K = positive_valve_parameter(initial_bulb_temperature_K, :initial_bulb_temperature_K)
    area_m2 = positive_valve_parameter(area_m2, :area_m2)
    ratio = positive_valve_parameter(laminar_pressure_ratio, :laminar_pressure_ratio)
    if ratio >= 1
        throw(ArgumentError("laminar_pressure_ratio must be less than 1"))
    end
    settings = ThermostaticExpansionValveSettings(capacity_spec, nominal_heat_W, maximum_heat_W,
        nominal_mass_flow_kg_s, maximum_mass_flow_kg_s, pressure_spec, condenser_pressure_Pa, evaporator_pressure_Pa,
        condensing_temperature_K, evaporating_temperature_K, subcooling_K, nominal_superheat_K, static_superheat_K,
        leakage_fraction)
    return expansion_valve_for_fluid(settings, Bool(bulb_dynamics), time_constant_s, initial_bulb_K, area_m2,
        ratio, DEFAULT_TWO_PHASE_FLUID)
end

"""
    expansion_valve_saturation_pressure(fluid, temperature_K)

온도 T [K]의 포화 압력 p_sat [Pa]이다 (포화 증기 행을 거꾸로 읽는다).
"""
function expansion_valve_saturation_pressure(fluid::TwoPhaseFluid, temperature_K)
    _, vapor_pressure = two_phase_saturation_pressures(fluid, temperature_K)
    return vapor_pressure
end

# 압력 p [Pa], 온도 지정 (과냉 −1, 과열 +1) ΔT [K]의 비엔탈피 h = u + p v [J/kg]와 비체적 v [m³/kg]다.
function expansion_valve_enthalpy(fluid::TwoPhaseFluid, p, offset_K, side)
    energy = two_phase_initial_energy(fluid, p, :temperature, offset_K; subcool_superheat=side)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy, p)
    volume = two_phase_specific_volume(fluid, unorm, p)
    return energy + p * volume, volume
end

"""
    expansion_valve_for_fluid(settings, bulb_dynamics, time_constant_s, initial_bulb_K, area_m2, ratio, fluid)

유체 물성으로 공칭 면적을 계산해 밸브를 만든다.
- 응축기 출구 액체: 압력 p_cond, 과냉 ΔT_sub의 비엔탈피 h_cond와 비체적 v_cond.
- 증발기 출구 증기: 압력 p_evap, 과열 ΔT의 비엔탈피 h_evap(ΔT).
- 공칭 ṁ_nom = Q_nom/(h_evap(ΔT_n) − h_cond). 최대 ṁ_max = Q_max/(h_evap(ΔT_max) − h_cond),
  ΔT_max = ΔT_s + (ΔT_n − ΔT_s) Q_max/Q_nom (완전 열림의 과열도, Simscape 수치로 확인).
- S = ṁ/√(2 (p_cond − p_evap)/v_cond). 누설 S_leak = f_leak S_nom.
"""
function expansion_valve_for_fluid(settings::ThermostaticExpansionValveSettings, bulb_dynamics, time_constant_s,
        initial_bulb_K, area_m2, ratio, fluid::TwoPhaseFluid)
    if settings.pressure_spec === :pressure
        condenser_Pa = settings.condenser_pressure_Pa
        evaporator_Pa = settings.evaporator_pressure_Pa
        evaporating_K = two_phase_temperature(fluid, 1.0, evaporator_Pa)
    else
        condenser_Pa = expansion_valve_saturation_pressure(fluid, settings.condensing_temperature_K)
        evaporator_Pa = expansion_valve_saturation_pressure(fluid, settings.evaporating_temperature_K)
        evaporating_K = settings.evaporating_temperature_K
    end
    liquid_enthalpy, liquid_volume = expansion_valve_enthalpy(fluid, condenser_Pa, settings.subcooling_K, -1)
    static_K = settings.static_superheat_K
    nominal_K = settings.nominal_superheat_K
    if settings.capacity_spec === :heat_transfer
        maximum_K = static_K + (nominal_K - static_K) * settings.maximum_heat_W / settings.nominal_heat_W
        nominal_enthalpy, _ = expansion_valve_enthalpy(fluid, evaporator_Pa, nominal_K, 1)
        maximum_enthalpy, _ = expansion_valve_enthalpy(fluid, evaporator_Pa, maximum_K, 1)
        nominal_flow = settings.nominal_heat_W / (nominal_enthalpy - liquid_enthalpy)
        maximum_flow = settings.maximum_heat_W / (maximum_enthalpy - liquid_enthalpy)
    else
        nominal_flow = settings.nominal_mass_flow_kg_s
        maximum_flow = settings.maximum_mass_flow_kg_s
    end
    flux = sqrt(2 * (condenser_Pa - evaporator_Pa) / liquid_volume)
    nominal_area = nominal_flow / flux
    maximum_area = maximum_flow / flux
    static_drop = expansion_valve_saturation_pressure(fluid, evaporating_K + static_K) - evaporator_Pa
    nominal_drop = expansion_valve_saturation_pressure(fluid, evaporating_K + nominal_K) - evaporator_Pa
    gain = nominal_area / (nominal_drop - static_drop)
    return ThermostaticExpansionValve2P(settings, bulb_dynamics, time_constant_s, initial_bulb_K, area_m2, ratio,
        fluid, nominal_area, maximum_area, settings.leakage_fraction * nominal_area, static_drop, gain)
end

function with_domain_parameters(component::ThermostaticExpansionValve2P, port_parameters)
    return expansion_valve_for_fluid(component.settings, component.bulb_dynamics, component.time_constant_s,
        component.initial_bulb_temperature_K, component.area_m2, component.laminar_pressure_ratio,
        port_parameters[1])
end

port_domains(::ThermostaticExpansionValve2P) = (TWO_PHASE_TWO_PORTS..., TWO_PHASE_PORT...)
port_node_suffixes(::ThermostaticExpansionValve2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., TWO_PHASE_PORT_SUFFIXES...)
component_internals(::ThermostaticExpansionValve2P) = 4
component_states(component::ThermostaticExpansionValve2P) = component.bulb_dynamics ? 1 : 0
initial_states(component::ThermostaticExpansionValve2P) =
    component.bulb_dynamics ? [component.initial_bulb_temperature_K] : Float64[]
component_outputs(::ThermostaticExpansionValve2P) = 1
initial_internals(component::ThermostaticExpansionValve2P) = two_phase_two_port_start(component.fluid)
limit_newton_step!(::ThermostaticExpansionValve2P, view, p, step) = limit_two_phase_two_port_step!(step, view)
is_linear(::ThermostaticExpansionValve2P) = false

# 감지 포트 S의 온도 T_S = T(ũ_S, p_S) [K]다 (실수 또는 이중수).
@inline function expansion_valve_sensed_temperature(fluid, p, u)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_temperature(fluid, unorm, p)
end

"""
    expansion_valve_bulb_pressure(fluid, temperature)

감지 구 압력 p_bulb = p_sat(T)다. 이중수 T에는 dp_sat/dT (중앙 차분, ±1 mK)를 곱한 편미분을 붙인다.
"""
expansion_valve_bulb_pressure(fluid, temperature::Float64) = expansion_valve_saturation_pressure(fluid, temperature)

function expansion_valve_bulb_pressure(fluid, temperature::LocalDual)
    value = dual_value(temperature)
    pressure = expansion_valve_saturation_pressure(fluid, value)
    step_K = 1e-3
    slope = (expansion_valve_saturation_pressure(fluid, value + step_K) -
        expansion_valve_saturation_pressure(fluid, value - step_K)) / (2 * step_K)
    return pressure + slope * (temperature - value)
end

"""
    expansion_valve_area(component, bulb_pressure, outlet_pressure)

유효 면적 S_eff = clamp(β ((p_bulb − p_B) − Δp_s), S_leak, S_max) [m²]다.
"""
@inline function expansion_valve_area(component::ThermostaticExpansionValve2P, bulb_pressure, outlet_pressure)
    area = component.area_gain_m2_Pa * (bulb_pressure - outlet_pressure - component.static_drop_Pa)
    return clamp(area, component.leakage_area_m2, component.maximum_area_m2)
end

# 감지 구 온도 T_b (실수 또는 이중수)다.
@inline function expansion_valve_bulb_temperature(component::ThermostaticExpansionValve2P, view, point, p_S, u_S)
    if component.bulb_dynamics
        return state(point, view, 1)
    end
    return expansion_valve_sensed_temperature(component.fluid, p_S, u_S)
end

@inline function evaluate!(residual, jacobian, component::ThermostaticExpansionValve2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(4))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(4)))
    pressure_a = values[1]
    pressure_b = values[3]
    mass_flow = values[7]
    bulb_temperature = expansion_valve_bulb_temperature(component, view, point, values[5], values[6])
    bulb_pressure = expansion_valve_bulb_pressure(fluid, bulb_temperature)
    area = expansion_valve_area(component, bulb_pressure, pressure_b)
    pressure_drop = pressure_a - pressure_b
    laminar_drop = (pressure_a + pressure_b) / 2 * (1 - component.laminar_pressure_ratio)
    upstream_volume = pressure_drop >= 0 ? two_phase_node_volume(fluid, pressure_a, values[2]) :
        two_phase_node_volume(fluid, pressure_b, values[4])
    # ṁ = S_eff √(2/v_in) Δp/(Δp² + Δp_lam²)^¼.
    flow_law = area * sqrt(2 / upstream_volume) * pressure_drop / (pressure_drop^2 + laminar_drop^2)^0.25
    flow_equation = mass_flow - flow_law
    balance_equation = values[8] + values[9]
    two_port = (values[1], values[2], values[3], values[4], values[7], values[8], values[9], values[10])
    energy_a, energy_b = two_phase_two_port_convection(fluid, component.area_m2, two_port)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b))
    return nothing
end

@inline function state_derivatives!(dx, component::ThermostaticExpansionValve2P, view, point, mode)
    if !component.bulb_dynamics
        return nothing
    end
    sensed = expansion_valve_sensed_temperature(component.fluid, across(point, view, 5), across(point, view, 6))
    dx[view.states[1]] = (sensed - state(point, view, 1)) / component.time_constant_s
    return nothing
end

"""
    expansion_valve_opening(component, bulb_temperature_K, outlet_pressure_Pa)

열림 비율 S_eff/S_max다 (Simscape 기록 `opening_area_fraction`).
"""
function expansion_valve_opening(component::ThermostaticExpansionValve2P, bulb_temperature_K, outlet_pressure_Pa)
    bulb_pressure = expansion_valve_saturation_pressure(component.fluid, bulb_temperature_K)
    return expansion_valve_area(component, bulb_pressure, outlet_pressure_Pa) / component.maximum_area_m2
end

@inline function component_outputs!(y, component::ThermostaticExpansionValve2P, view, point, mode)
    p_S = across(point, view, 5)
    u_S = across(point, view, 6)
    bulb_temperature = expansion_valve_bulb_temperature(component, view, point, p_S, u_S)
    y[view.outputs[1]] = expansion_valve_opening(component, bulb_temperature, across(point, view, 3))
    return nothing
end
