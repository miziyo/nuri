# 습공기 습기·미량 기체 원천: 원천 포트 (S)의 Moisture Source (MA), Trace Gas Source (MA)와
# 체적실 안의 상수 원천이 함께 쓰는 식.

# S 포트 하나: 에너지 쪽 (사용자 절점, T와 Φ)과 수증기 쪽 (짝 절점 "#W", x_w와 ṁ_w).
const MOIST_AIR_SOURCE_PORT = (MoistAirSourceEnergy, MoistAirSourceWater)
const MOIST_AIR_SOURCE_PORT_SUFFIXES = ("", MOIST_AIR_WATER_SUFFIX)

"""
    moisture_source_inflow(air, added_kg_s, moisture_temperature_K, chamber_temperature_K; vapor=true,
        vapor_from_liquid=false) -> (ṁ_w [kg/s], Φ [W])

습기 원천이 체적실에 주는 수증기 유량과 에너지 유량이다 (Simscape Moisture Source (MA)의 S 포트 식).
M = `added_kg_s` (> 0이면 더함, < 0이면 뺌)일 때
- T_S = T_moisture (M ≥ 0), 체적실 온도 T (M < 0),
- h = h_w(T_S) (수증기), h_w(T_S) − h_vap(T_S) (`vapor_from_liquid`, 액체에서 증발하거나 액체로 응결),
- ṁ_w = M, Φ = M h다.
`vapor = false` (물방울 원천)이면 물방울 모델이 없으므로 (059e1) 둘 다 0이다.
"""
function moisture_source_inflow(air::MoistAirProperties, added_kg_s, moisture_temperature_K, chamber_temperature_K;
        vapor=true, vapor_from_liquid=false)
    zero_flow = zero(added_kg_s) * zero(chamber_temperature_K)
    if !vapor
        return zero_flow, zero_flow
    end
    # 더하면 원천의 온도, 빼면 체적실의 온도에서 엔탈피를 계산한다.
    source_temperature_K = chamber_temperature_K
    if added_kg_s >= 0
        source_temperature_K = zero(chamber_temperature_K) + moisture_temperature_K
    end
    enthalpy = water_vapor_enthalpy(air, source_temperature_K)
    if vapor_from_liquid
        enthalpy = condensed_water_enthalpy(air, source_temperature_K)
    end
    vapor_flow = added_kg_s + zero_flow
    energy_flow = added_kg_s * enthalpy
    return vapor_flow, energy_flow
end

"""
    ChamberMoistureSource(; mode=:none, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15,
        trace_gas_mass_flow_kg_s=0, trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)

체적실의 습기·미량 기체 원천 설정이다 (Simscape `moisture_trace_gas_source`).
- `:none`: 원천 없음.
- `:constant`: 체적실 안의 상수 습기 원천 (`moisture_source_inflow`, M = moisture_mass_flow_kg_s,
  T_moisture = T_atm 또는 지정 온도)과 상수 미량 기체 원천 (미량 기체 모델이 없으므로 효과 없음).
- `:controlled`: 체적실에 S 포트를 더한다. 원천은 S 포트에 이은 부품이 정한다.
검사: 고를 수 있는 값, 온도 > 0.
"""
struct ChamberMoistureSource
    mode::Symbol
    vapor::Bool
    vapor_from_liquid::Bool
    moisture_mass_flow_kg_s::Float64
    atmospheric_temperature::Bool
    moisture_temperature_K::Float64
end

function ChamberMoistureSource(; mode=:none, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15,
        trace_gas_mass_flow_kg_s=0, trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)
    mode = liquid_choice(mode, :moisture_trace_gas_source, (:none, :constant, :controlled))
    moisture_source_spec = liquid_choice(moisture_source_spec, :moisture_source_spec, (:water_vapor, :water_droplets))
    vapor_from_liquid = liquid_flag(vapor_from_liquid, :vapor_from_liquid)
    moisture_mass_flow_kg_s = liquid_parameter(moisture_mass_flow_kg_s, :moisture_mass_flow_kg_s)
    moisture_temperature_spec = liquid_choice(moisture_temperature_spec, :moisture_temperature_spec,
        (:atmospheric, :specified))
    moisture_temperature_K = positive_liquid_parameter(moisture_temperature_K, :moisture_temperature_K)
    # 미량 기체 원천: 미량 기체 모델이 없으므로 (059e1) 값은 검사만 한다.
    liquid_parameter(trace_gas_mass_flow_kg_s, :trace_gas_mass_flow_kg_s)
    liquid_choice(trace_gas_temperature_spec, :trace_gas_temperature_spec, (:atmospheric, :specified))
    positive_liquid_parameter(trace_gas_temperature_K, :trace_gas_temperature_K)
    return ChamberMoistureSource(mode, moisture_source_spec === :water_vapor, vapor_from_liquid,
        moisture_mass_flow_kg_s, moisture_temperature_spec === :atmospheric, moisture_temperature_K)
end

"""
    chamber_constant_moisture_inflow(source, air, chamber_temperature_K) -> (ṁ_w [kg/s], Φ [W])

`:constant` 원천이 체적실에 주는 수증기 유량과 에너지 유량이다. 다른 모드는 0이다.
"""
function chamber_constant_moisture_inflow(source::ChamberMoistureSource, air::MoistAirProperties,
        chamber_temperature_K)
    if source.mode !== :constant
        return 0.0, 0.0
    end
    moisture_temperature_K = source.moisture_temperature_K
    if source.atmospheric_temperature
        moisture_temperature_K = air.atmospheric_temperature_K
    end
    return moisture_source_inflow(air, source.moisture_mass_flow_kg_s, moisture_temperature_K,
        chamber_temperature_K; vapor=source.vapor, vapor_from_liquid=source.vapor_from_liquid)
end

"""
    stamp_moist_air_source_port!(residual, jacobian, view, point, energy_port, energy_column, vapor_column, T, x_w)

습공기 체적 블록 (체적실, 관, 기계 변환기)의 S 포트 식이다. S 포트 (절점 `s`, `s#W`)에서 들어오는
Φ_S, ṁ_w,S가 내부 미지수 (energy_column, vapor_column)이고, 식은 T_S = T, x_w,S = x_w (체적 상태)다.
"""
function stamp_moist_air_source_port!(residual, jacobian, view, point, energy_port, energy_column, vapor_column, T,
        x_w)
    water_port = energy_port + 1
    add_flow!(residual, view, energy_port, point.z[energy_column])
    add_flow!(residual, view, water_port, point.z[vapor_column])
    add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)
    add_jacobian!(jacobian, port_node(view, water_port), vapor_column, 1.0)
    residual[energy_column] += across(point, view, energy_port) - T
    add_jacobian!(jacobian, energy_column, port_node(view, energy_port), 1.0)
    residual[vapor_column] += across(point, view, water_port) - x_w
    add_jacobian!(jacobian, vapor_column, port_node(view, water_port), 1.0)
    return nothing
end

"""
    moist_air_source_inflow(source, air, T, point, energy_column, vapor_column) -> (ṁ_w,S [kg/s], Φ_S [W])

습공기 체적이 습기 원천에서 받는 유량이다. `:controlled`이면 S 포트의 내부 미지수 값,
다른 모드는 `chamber_constant_moisture_inflow`다 (T는 체적 온도).
"""
function moist_air_source_inflow(source::ChamberMoistureSource, air::MoistAirProperties, T, point, energy_column,
        vapor_column)
    if source.mode === :controlled
        return point.z[vapor_column], point.z[energy_column]
    end
    return chamber_constant_moisture_inflow(source, air, T)
end

"""
    MoistureSourceMA(; source_type=:controlled, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, temperature_spec=:atmospheric, moisture_temperature_K=293.15)

S 포트에 습기를 더하거나 뺀다 (Simscape Moisture Source (MA)). S 포트를 가진 체적실이 받는 유량은
`moisture_source_inflow`(M, T_moisture, T_S)이고 부품으로 들어가는 흐름은 그 반대 (−ṁ_w, −Φ)다.
T_S는 S 절점 온도 (체적실 온도)다.
- `:constant`: M = moisture_mass_flow_kg_s, T_moisture = T_atm (`:atmospheric`) 또는 moisture_temperature_K.
- `:controlled`: 입력 (1) M [kg/s], (2) T [K], T_moisture = clamp(T, T_min, T_max).
검사: 고를 수 있는 값, 온도 > 0.
"""
struct MoistureSourceMA <: Component
    controlled::Bool
    vapor::Bool
    vapor_from_liquid::Bool
    moisture_mass_flow_kg_s::Float64
    atmospheric_temperature::Bool
    moisture_temperature_K::Float64
    air::MoistAirProperties
end

function MoistureSourceMA(; source_type=:controlled, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, temperature_spec=:atmospheric, moisture_temperature_K=293.15)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    moisture_source_spec = liquid_choice(moisture_source_spec, :moisture_source_spec, (:water_vapor, :water_droplets))
    vapor_from_liquid = liquid_flag(vapor_from_liquid, :vapor_from_liquid)
    moisture_mass_flow_kg_s = liquid_parameter(moisture_mass_flow_kg_s, :moisture_mass_flow_kg_s)
    temperature_spec = liquid_choice(temperature_spec, :temperature_spec, (:atmospheric, :specified))
    moisture_temperature_K = positive_liquid_parameter(moisture_temperature_K, :moisture_temperature_K)
    return MoistureSourceMA(source_type === :controlled, moisture_source_spec === :water_vapor, vapor_from_liquid,
        moisture_mass_flow_kg_s, temperature_spec === :atmospheric, moisture_temperature_K, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::MoistureSourceMA, port_parameters)
    return MoistureSourceMA(component.controlled, component.vapor, component.vapor_from_liquid,
        component.moisture_mass_flow_kg_s, component.atmospheric_temperature, component.moisture_temperature_K,
        port_parameters[1])
end

port_domains(::MoistureSourceMA) = MOIST_AIR_SOURCE_PORT
port_node_suffixes(::MoistureSourceMA) = MOIST_AIR_SOURCE_PORT_SUFFIXES
component_inputs(component::MoistureSourceMA) = component.controlled ? 2 : 0
is_linear(::MoistureSourceMA) = false

# 원천의 (M [kg/s], T_moisture [K]).
function moisture_source_setting(component::MoistureSourceMA, view, point)
    air = component.air
    if component.controlled
        temperature_K = clamp(input(point, view, 2), air.minimum_temperature_K, air.maximum_temperature_K)
        return input(point, view, 1), temperature_K
    end
    if component.atmospheric_temperature
        return component.moisture_mass_flow_kg_s, air.atmospheric_temperature_K
    end
    return component.moisture_mass_flow_kg_s, component.moisture_temperature_K
end

@inline function evaluate!(residual, jacobian, component::MoistureSourceMA, view, point, mode)
    added_kg_s, moisture_temperature_K = moisture_source_setting(component, view, point)
    # S 절점 온도에 대한 편미분은 이중수로 구한다 (빼는 경우만 0이 아니다).
    temperature, = seed_duals((across(point, view, 1),))
    vapor_flow, energy_flow = moisture_source_inflow(component.air, added_kg_s, moisture_temperature_K,
        temperature; vapor=component.vapor, vapor_from_liquid=component.vapor_from_liquid)
    # 부품으로 들어가는 흐름은 체적실이 받는 유량의 반대다.
    energy_node = port_node(view, 1)
    add_flow!(residual, view, 1, -dual_value(energy_flow))
    add_flow!(residual, view, 2, -dual_value(vapor_flow))
    add_jacobian!(jacobian, energy_node, energy_node, -energy_flow.partials[1])
    return nothing
end

"""
    TraceGasSourceMA(; source_type=:controlled, trace_gas_mass_flow_kg_s=0, temperature_spec=:atmospheric,
        trace_gas_temperature_K=293.15)

S 포트에 미량 기체를 더하거나 뺀다 (Simscape Trace Gas Source (MA)). 미량 기체 모델이 없으므로 (059e1)
ṁ_g = 0, Φ = 0이다 (Simscape의 미량 기체 모델 `none`과 같음). `:controlled`는 입력 (1) M, (2) T를 받고 쓰지 않는다.
검사: 고를 수 있는 값, 온도 > 0.
"""
struct TraceGasSourceMA <: Component
    controlled::Bool
end

function TraceGasSourceMA(; source_type=:controlled, trace_gas_mass_flow_kg_s=0, temperature_spec=:atmospheric,
        trace_gas_temperature_K=293.15)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    liquid_parameter(trace_gas_mass_flow_kg_s, :trace_gas_mass_flow_kg_s)
    liquid_choice(temperature_spec, :temperature_spec, (:atmospheric, :specified))
    positive_liquid_parameter(trace_gas_temperature_K, :trace_gas_temperature_K)
    return TraceGasSourceMA(source_type === :controlled)
end

port_domains(::TraceGasSourceMA) = MOIST_AIR_SOURCE_PORT
port_node_suffixes(::TraceGasSourceMA) = MOIST_AIR_SOURCE_PORT_SUFFIXES
component_inputs(component::TraceGasSourceMA) = component.controlled ? 2 : 0
evaluate!(residual, jacobian, ::TraceGasSourceMA, view, point, mode) = nothing
