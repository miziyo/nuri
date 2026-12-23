# 작업 508d: Cooling Tower (TL-MA), 공기 조건을 입력 신호로 받는 방식 (InputSignals).
# 원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 탐침 (2026-12-23,
# benchmarks/data/simscape_lib_fluid_systems_508d_cooling_tower.csv)으로 맞췄다 (docs/tasks/508d-cooling-tower.md).
#
# 충전재 (fill)는 상태가 없는 유효도 모델이다 (Merkel 꼴). 엔탈피는 모두 건공기 1 kg당이다.
# - 포화 엔탈피 h_s(T) = h(T, W_s(T)), W_s는 포화 상대 습도 RH_ws에서의 습도비다 (잠열 포함).
# - c_s = (h_s(T_in) − h_s(T_ref))/(T_in − T_ref), T_ref는 수조 온도 (수조가 없으면 충전재 출구 온도).
# - C_TL = ṁ_TL c_p,TL(T_in)/c_s, C_MA = ṁ_ag (건공기 유량), C_r = C_min/C_max.
# - NTU = UA/(C_min c_p,MA), UA = UA_N (ṁ_ag μ_N/(ṁ_ag,N μ))^0.8 (Pr/Pr_N)^(1/3) (k/k_N) (건공기 μ, k, Pr).
# - 역류: ε = ε_counter(NTU, 0.999 C_r), 교차류: ε = 1 − exp(−(1 − e^(−C_r NTU))/C_r).
# - 물이 잃는 에너지 Q_c = ε C_min (h_s(T_in) − h_MA,in).
# - h_s,eff = h_MA,in + ε (h_s(T_in) − h_MA,in)/(1 − e^(−NTU)), T_eff = T_in − (h_s(T_in) − h_s,eff)/c_s,
#   증발 E = C_min (W_s(T_eff) − W_in)(1 − e^(−NTU)), 출력 열 Q = Q_c − h_TL(T_eff) E.
# - 충전재 출구: ṁ = (1 − λ) ṁ_A1 − E, Φ = (1 − λ) Φ_A1 − Q_c (λ는 비산 비율). 역류 (ṁ_A1 ≤ 0)이면 Q_c = E = 0.
# 명목 보정: Q_N = ṁ_N (h_TL(T_in,N) − h_TL(T_out,N)), ε_N = Q_N/(C_min,N (h_s(T_in,N) − h_MA,N)),
# NTU_N은 ε 식을 거꾸로 푼 값, UA_N = NTU_N C_min,N c_p,MA,N. 명목 공기 유량은 C_r = 1 (C_MA,N = C_TL,N)이다
# (전체 명목 조건을 고르면 주어진 공기 유량).

const COOLING_TOWER_ARRANGEMENTS = (:counter, :cross)
const COOLING_TOWER_CAPACITY_SPECS = (:mass_flow, :volumetric_flow, :cooling_tower, :cooling_evaporator)
const COOLING_TOWER_AIR_FLOW_SPECS = (:mass_flow, :volumetric_flow, :fan_power)
const COOLING_TOWER_HUMIDITY_SPECS = (:relative_humidity, :specific_humidity, :mole_fraction, :humidity_ratio,
    :wet_bulb_temperature)
const COOLING_TOWER_REYNOLDS_EXPONENT = 0.8
const COOLING_TOWER_PRANDTL_EXPONENT = 1 / 3
const COOLING_TOWER_COUNTER_RATIO_SCALE = 0.999

"""
    CoolingTowerTLMA(; flow_arrangement=:counter, capacity_spec=:volumetric_flow, nominal_mass_flow_kg_s=42.7,
        nominal_volumetric_flow_m3_h=154, nominal_tower_heat_W=1e6, nominal_evaporator_heat_W=8e5,
        nominal_inlet_temperature_K=308.15, nominal_outlet_temperature_K=302.59, basin=true, basin_area_m2=8,
        area_A1_m2=0.01, area_B1_m2=0.01, drift_fraction=0, auto_replenish=true, makeup_temperature_K=288.15,
        nominal_initial_temperature=true, initial_temperature_K=302.59, initial_level_m=0.2, gravity_m_s2=9.81,
        air_flow_spec=:volumetric_flow, nominal_fan_power_W=7500, humidity_spec=:wet_bulb_temperature,
        full_nominal_condition=false, nominal_air_flow_spec=:volumetric_flow, nominal_air_mass_flow_kg_s=36,
        nominal_air_volumetric_flow_m3_s=30, nominal_air_pressure_Pa=101325, nominal_air_temperature_K=307.43,
        nominal_humidity_spec=:wet_bulb_temperature, nominal_humidity=298.71, saturation_humidity=1,
        air=DEFAULT_MOIST_AIR)

Simscape Cooling Tower (TL-MA)의 입력 신호 방식이다. 포트는 열액체 A1 (충전재 입구), B1 (수조 출구)이다.
입력: (공기 유량 [kg/s, m³/s 또는 팬 일률 W], 공기 압력 [Pa], 공기 온도 [K], 습도 [`humidity_spec` 단위]),
자동 보충을 끄면 보충수 (부피 유량 [m³/s], 온도 [K])가 뒤에 붙는다.
출력: (Q [W], E [kg/s], 팬 일률 [W], 수조 수위 [m]). 팬 일률은 P_N (q/q_N)³이다.
상태: 수조 질량 M [kg]과 수조 온도 T_b [K]. 수조 압력 p_B1 = p_air + ρ g L − [ṁ_B1 < 0] ṁ_B1²/(2 ρ A_B1²),
A1 압력은 p_air다. 자동 보충은 수조 질량이 줄지 않게 T_makeup의 물을 넣는다.
`air`는 공기 쪽 습공기 물성이다 (Simscape는 내장 기본 표를 쓴다).
"""
struct CoolingTowerTLMA <: Component
    flow_arrangement::Symbol
    basin::Bool
    basin_area_m2::Float64
    area_A1_m2::Float64
    area_B1_m2::Float64
    drift_fraction::Float64
    auto_replenish::Bool
    makeup_temperature_K::Float64
    initial_temperature_K::Float64
    initial_level_m::Float64
    gravity_m_s2::Float64
    air_flow_spec::Symbol
    nominal_fan_power_W::Float64
    humidity_spec::Symbol
    saturation_humidity::Float64
    nominal_conductance_W_K::Float64
    nominal_air_flow_kg_s::Float64
    nominal_air_volumetric_flow_m3_s::Float64
    nominal_viscosity_Pa_s::Float64
    nominal_conductivity_W_mK::Float64
    nominal_prandtl::Float64
    air::MoistAirProperties
    fluid::ThermalLiquidFluid
    settings::NamedTuple
end

function cooling_tower_choice(value, choices, name)
    if value ∉ choices
        throw(ArgumentError("$name must be one of $(choices)"))
    end
    return value
end

# 포화 습공기 비엔탈피 [J/kg 건공기]와 포화 습도비.
function cooling_tower_saturation_ratio(air, p, T, saturation_humidity)
    saturation = saturation_specific_humidity(air, p, T, saturation_humidity)
    return saturation / (1 - saturation)
end

function cooling_tower_dry_enthalpy(air, T, humidity_ratio)
    vapor = water_vapor_enthalpy(air, T) + air.phase_change_reference_enthalpy_J_kg
    return dry_air_enthalpy(air, T) + humidity_ratio * vapor
end

cooling_tower_saturated_enthalpy(air, p, T, saturation_humidity) =
    cooling_tower_dry_enthalpy(air, T, cooling_tower_saturation_ratio(air, p, T, saturation_humidity))

# c_s: T_in과 T_ref 사이 포화 엔탈피 기울기 (두 온도가 같으면 접선).
function cooling_tower_saturation_slope(air, p, inlet_K, reference_K, saturation_humidity)
    gap = inlet_K - reference_K
    if abs(gap) < 1e-6
        step = 1e-3
        upper = cooling_tower_saturated_enthalpy(air, p, inlet_K + step, saturation_humidity)
        lower = cooling_tower_saturated_enthalpy(air, p, inlet_K - step, saturation_humidity)
        return (upper - lower) / (2 * step)
    end
    upper = cooling_tower_saturated_enthalpy(air, p, inlet_K, saturation_humidity)
    lower = cooling_tower_saturated_enthalpy(air, p, reference_K, saturation_humidity)
    return (upper - lower) / gap
end

function cooling_tower_effectiveness(arrangement, ntu, ratio)
    if arrangement === :cross
        if ratio < 1e-9
            return 1 - exp(-ntu)
        end
        return 1 - exp(-(1 - exp(-ratio * ntu)) / ratio)
    end
    scaled = COOLING_TOWER_COUNTER_RATIO_SCALE * ratio
    decay = exp(-ntu * (1 - scaled))
    return (1 - decay) / (1 - scaled * decay)
end

function cooling_tower_inverse_effectiveness(arrangement, effectiveness, ratio)
    lower = 0.0
    upper = 1.0
    while cooling_tower_effectiveness(arrangement, upper, ratio) < effectiveness
        upper *= 2
        if upper > 1e6
            throw(ArgumentError("nominal cooling tower effectiveness is not reachable"))
        end
    end
    for _ in 1:200
        middle = (lower + upper) / 2
        if cooling_tower_effectiveness(arrangement, middle, ratio) > effectiveness
            upper = middle
        else
            lower = middle
        end
    end
    return (lower + upper) / 2
end

# 건공기 μ, k, Pr (충전재 열전달 비율용).
function cooling_tower_air_transport(air, T)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, T, 0.0)
    conductivity = moist_air_transport_mixture(air, air.air_conductivity_W_mK, air.vapor_conductivity_W_mK, T, 0.0)
    specific_heat = moist_air_specific_heat(air, T, 0.0)
    return viscosity, conductivity, specific_heat * viscosity / conductivity
end

cooling_tower_liquid_enthalpy(fluid, T, p) = tl_internal_energy(fluid, T, p).value + p / tl_density(fluid, T, p).value

function CoolingTowerTLMA(; keywords...)
    return cooling_tower_build(DEFAULT_THERMAL_LIQUID; keywords...)
end

# 명목 보정은 열액체 물성에 달려 있어 회로망 물성이 정해질 때 (`with_domain_parameters`) 다시 한다.
function cooling_tower_build(fluid; flow_arrangement=:counter, capacity_spec=:volumetric_flow, nominal_mass_flow_kg_s=42.7,
        nominal_volumetric_flow_m3_h=154, nominal_tower_heat_W=1e6, nominal_evaporator_heat_W=8e5,
        nominal_inlet_temperature_K=308.15, nominal_outlet_temperature_K=302.59, basin=true, basin_area_m2=8,
        area_A1_m2=0.01, area_B1_m2=0.01, drift_fraction=0, auto_replenish=true, makeup_temperature_K=288.15,
        nominal_initial_temperature=true, initial_temperature_K=302.59, initial_level_m=0.2, gravity_m_s2=9.81,
        air_flow_spec=:volumetric_flow, nominal_fan_power_W=7500, humidity_spec=:wet_bulb_temperature,
        full_nominal_condition=false, nominal_air_flow_spec=:volumetric_flow, nominal_air_mass_flow_kg_s=36,
        nominal_air_volumetric_flow_m3_s=30, nominal_air_pressure_Pa=101325, nominal_air_temperature_K=307.43,
        nominal_humidity_spec=:wet_bulb_temperature, nominal_humidity=298.71, saturation_humidity=1,
        air=DEFAULT_MOIST_AIR)
    settings = (; flow_arrangement, capacity_spec, nominal_mass_flow_kg_s, nominal_volumetric_flow_m3_h,
        nominal_tower_heat_W, nominal_evaporator_heat_W, nominal_inlet_temperature_K, nominal_outlet_temperature_K,
        basin, basin_area_m2, area_A1_m2, area_B1_m2, drift_fraction, auto_replenish, makeup_temperature_K,
        nominal_initial_temperature, initial_temperature_K, initial_level_m, gravity_m_s2, air_flow_spec,
        nominal_fan_power_W, humidity_spec, full_nominal_condition, nominal_air_flow_spec,
        nominal_air_mass_flow_kg_s, nominal_air_volumetric_flow_m3_s, nominal_air_pressure_Pa,
        nominal_air_temperature_K, nominal_humidity_spec, nominal_humidity, saturation_humidity, air)
    arrangement = cooling_tower_choice(flow_arrangement, COOLING_TOWER_ARRANGEMENTS, :flow_arrangement)
    capacity = cooling_tower_choice(capacity_spec, COOLING_TOWER_CAPACITY_SPECS, :capacity_spec)
    air_spec = cooling_tower_choice(air_flow_spec, COOLING_TOWER_AIR_FLOW_SPECS, :air_flow_spec)
    humidity = cooling_tower_choice(humidity_spec, COOLING_TOWER_HUMIDITY_SPECS, :humidity_spec)
    nominal_humidity_kind = cooling_tower_choice(nominal_humidity_spec, COOLING_TOWER_HUMIDITY_SPECS,
        :nominal_humidity_spec)
    nominal_flow_kind = cooling_tower_choice(nominal_air_flow_spec, (:mass_flow, :volumetric_flow),
        :nominal_air_flow_spec)
    inlet_K = positive_liquid_parameter(nominal_inlet_temperature_K, :nominal_inlet_temperature_K)
    outlet_K = positive_liquid_parameter(nominal_outlet_temperature_K, :nominal_outlet_temperature_K)
    if outlet_K >= inlet_K
        throw(ArgumentError("nominal_outlet_temperature_K must be below the inlet temperature"))
    end
    positive_liquid_parameter(basin_area_m2, :basin_area_m2)
    positive_liquid_parameter(area_A1_m2, :area_A1_m2)
    positive_liquid_parameter(area_B1_m2, :area_B1_m2)
    positive_liquid_parameter(makeup_temperature_K, :makeup_temperature_K)
    positive_liquid_parameter(initial_level_m, :initial_level_m)
    positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    positive_liquid_parameter(nominal_fan_power_W, :nominal_fan_power_W)
    positive_liquid_parameter(nominal_air_pressure_Pa, :nominal_air_pressure_Pa)
    positive_liquid_parameter(nominal_air_temperature_K, :nominal_air_temperature_K)
    positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    if drift_fraction < 0 || drift_fraction >= 1
        throw(ArgumentError("drift_fraction must lie in [0, 1)"))
    end
    if saturation_humidity > 1
        throw(ArgumentError("saturation_humidity must not exceed 1"))
    end

    # 열액체 명목 유량과 열.
    pressure_atm = fluid.atmospheric_pressure_Pa
    enthalpy_drop = cooling_tower_liquid_enthalpy(fluid, inlet_K, pressure_atm) - cooling_tower_liquid_enthalpy(fluid, outlet_K, pressure_atm)
    if capacity === :mass_flow
        liquid_flow = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    elseif capacity === :volumetric_flow
        volumetric = positive_liquid_parameter(nominal_volumetric_flow_m3_h, :nominal_volumetric_flow_m3_h) / 3600
        liquid_flow = volumetric * tl_density(fluid, inlet_K, pressure_atm).value
    elseif capacity === :cooling_tower
        liquid_flow = positive_liquid_parameter(nominal_tower_heat_W, :nominal_tower_heat_W) / enthalpy_drop
    else
        liquid_flow = 1.25 * positive_liquid_parameter(nominal_evaporator_heat_W, :nominal_evaporator_heat_W) /
            enthalpy_drop
    end
    nominal_heat = liquid_flow * enthalpy_drop

    # 명목 공기 상태.
    air_pressure = nominal_air_pressure_Pa
    air_K = nominal_air_temperature_K
    air_humidity = moist_air_specific_humidity(air, air_pressure, air_K, nominal_humidity_kind, nominal_humidity;
        saturation_humidity=saturation_humidity)
    slope = cooling_tower_saturation_slope(air, air_pressure, inlet_K, outlet_K, saturation_humidity)
    liquid_capacity = liquid_flow * tl_specific_heat(fluid, inlet_K, pressure_atm).value / slope
    if full_nominal_condition
        if nominal_flow_kind === :mass_flow
            moist_flow = positive_liquid_parameter(nominal_air_mass_flow_kg_s, :nominal_air_mass_flow_kg_s)
        else
            density = air_pressure / (moist_air_gas_constant(air, air_humidity) * air_K)
            moist_flow = density * positive_liquid_parameter(nominal_air_volumetric_flow_m3_s,
                :nominal_air_volumetric_flow_m3_s)
        end
        air_capacity = moist_flow * (1 - air_humidity)
    else
        air_capacity = liquid_capacity
    end
    smaller = min(liquid_capacity, air_capacity)
    ratio = smaller / max(liquid_capacity, air_capacity)
    inlet_enthalpy = cooling_tower_dry_enthalpy(air, air_K, air_humidity / (1 - air_humidity))
    saturated = cooling_tower_saturated_enthalpy(air, air_pressure, inlet_K, saturation_humidity)
    effectiveness = nominal_heat / (smaller * (saturated - inlet_enthalpy))
    if effectiveness <= 0 || effectiveness >= 1
        throw(ArgumentError("nominal cooling tower conditions give effectiveness $(effectiveness)"))
    end
    ntu = cooling_tower_inverse_effectiveness(arrangement, effectiveness, ratio)
    conductance = ntu * smaller * moist_air_specific_heat(air, air_K, air_humidity)
    viscosity, conductivity, prandtl = cooling_tower_air_transport(air, air_K)
    density = air_pressure / (moist_air_gas_constant(air, air_humidity) * air_K)
    nominal_volumetric = air_capacity / (1 - air_humidity) / density

    start_K = nominal_initial_temperature ? outlet_K :
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return CoolingTowerTLMA(arrangement, basin, basin_area_m2, area_A1_m2, area_B1_m2, drift_fraction,
        auto_replenish, makeup_temperature_K, start_K, initial_level_m, gravity_m_s2, air_spec, nominal_fan_power_W,
        humidity, saturation_humidity, conductance, air_capacity, nominal_volumetric, viscosity, conductivity, prandtl,
        air, fluid, settings)
end

function with_domain_parameters(component::CoolingTowerTLMA, port_parameters)
    return cooling_tower_build(port_parameters[1]; component.settings...)
end

port_domains(::CoolingTowerTLMA) = (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy)
port_node_suffixes(::CoolingTowerTLMA) = ("", THERMAL_LIQUID_ENERGY_SUFFIX, "", THERMAL_LIQUID_ENERGY_SUFFIX)
component_states(::CoolingTowerTLMA) = 2
# 내부 미지수: (ṁ, Φ, T_c) A1, (ṁ, Φ, T_c) B1, Q_c, E, 충전재 출구 온도 T_fo.
component_internals(::CoolingTowerTLMA) = 9
component_inputs(component::CoolingTowerTLMA) = component.auto_replenish ? 4 : 6
component_outputs(::CoolingTowerTLMA) = 4
is_linear(::CoolingTowerTLMA) = false
has_state_dependent_coefficients(::CoolingTowerTLMA) = true

function initial_states(component::CoolingTowerTLMA)
    pressure = component.fluid.atmospheric_pressure_Pa
    density = tl_density(component.fluid, component.initial_temperature_K, pressure).value
    return [density * component.basin_area_m2 * component.initial_level_m, component.initial_temperature_K]
end

function initial_internals(component::CoolingTowerTLMA)
    T = component.initial_temperature_K
    return [0.0, 0.0, T, 0.0, 0.0, T, 0.0, 0.0, T]
end

function limit_newton_step!(component::CoolingTowerTLMA, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    for k in (3, 6, 9)
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

# 입력에서 공기 상태: (p, T, x_w, ṁ_ag, 부피 유량 q).
function cooling_tower_air_state(component::CoolingTowerTLMA, view, point)
    air = component.air
    pressure = max(input(point, view, 2), air.minimum_pressure_Pa)
    temperature = clamp(input(point, view, 3), air.minimum_temperature_K, air.maximum_temperature_K)
    humidity = moist_air_specific_humidity(air, pressure, temperature, component.humidity_spec, input(point, view, 4);
        saturation_humidity=component.saturation_humidity)
    density = pressure / (moist_air_gas_constant(air, humidity) * temperature)
    flow_input = input(point, view, 1)
    if component.air_flow_spec === :mass_flow
        moist_flow = max(flow_input, 0.0)
        volumetric = moist_flow / density
    elseif component.air_flow_spec === :volumetric_flow
        volumetric = max(flow_input, 0.0)
        moist_flow = density * volumetric
    else
        volumetric = component.nominal_air_volumetric_flow_m3_s * cbrt(max(flow_input, 0.0) /
            component.nominal_fan_power_W)
        moist_flow = density * volumetric
    end
    return (; pressure, temperature, humidity, dry_flow=moist_flow * (1 - humidity), volumetric)
end

function cooling_tower_reference_K(component::CoolingTowerTLMA, view, point, outlet_K)
    return component.basin ? state(point, view, 2) : outlet_K
end

"""
    cooling_tower_fill(component, liquid_flow, inlet_K, reference_K, air_state)

충전재 식 (파일 머리 주석)이다. (; heat_W = Q_c, evaporation_kg_s = E, output_heat_W = Q, ε, NTU, C_r, T_eff)를
반환한다. 열액체 유량이 0 이하이거나 공기 유량이 0이면 모두 0이다.
"""
function cooling_tower_fill(component::CoolingTowerTLMA, liquid_flow, inlet_K, reference_K, air_state)
    air = component.air
    fluid = component.fluid
    p = air_state.pressure
    zero = (; heat_W=0.0, evaporation_kg_s=0.0, output_heat_W=0.0, effectiveness=0.0, ntu=0.0, ratio=0.0,
        effective_K=inlet_K)
    if liquid_flow <= 0 || air_state.dry_flow <= 0
        return zero
    end
    saturation = component.saturation_humidity
    slope = cooling_tower_saturation_slope(air, p, inlet_K, reference_K, saturation)
    liquid_capacity = liquid_flow * tl_specific_heat(fluid, inlet_K, p).value / slope
    air_capacity = air_state.dry_flow
    smaller = min(liquid_capacity, air_capacity)
    ratio = smaller / max(liquid_capacity, air_capacity)
    viscosity, conductivity, prandtl = cooling_tower_air_transport(air, air_state.temperature)
    reynolds_ratio = (air_capacity / viscosity) / (component.nominal_air_flow_kg_s / component.nominal_viscosity_Pa_s)
    conductance = component.nominal_conductance_W_K * reynolds_ratio^COOLING_TOWER_REYNOLDS_EXPONENT *
        (prandtl / component.nominal_prandtl)^COOLING_TOWER_PRANDTL_EXPONENT *
        conductivity / component.nominal_conductivity_W_mK
    specific_heat = moist_air_specific_heat(air, air_state.temperature, air_state.humidity)
    ntu = conductance / (smaller * specific_heat)
    effectiveness = cooling_tower_effectiveness(component.flow_arrangement, ntu, ratio)
    inlet_ratio = air_state.humidity / (1 - air_state.humidity)
    inlet_enthalpy = cooling_tower_dry_enthalpy(air, air_state.temperature, inlet_ratio)
    saturated = cooling_tower_saturated_enthalpy(air, p, inlet_K, saturation)
    heat = effectiveness * smaller * (saturated - inlet_enthalpy)
    transfer = 1 - exp(-ntu)
    effective_enthalpy = inlet_enthalpy + effectiveness * (saturated - inlet_enthalpy) / transfer
    effective_K = inlet_K - (saturated - effective_enthalpy) / slope
    effective_ratio = cooling_tower_saturation_ratio(air, p, effective_K, saturation)
    evaporation = smaller * (effective_ratio - inlet_ratio) * transfer
    output_heat = heat - cooling_tower_liquid_enthalpy(fluid, effective_K, p) * evaporation
    return (; heat_W=heat, evaporation_kg_s=evaporation, output_heat_W=output_heat, effectiveness, ntu, ratio,
        effective_K)
end

# Q_c, E 열의 값. values = (ṁ_A1, T_c,A1, T_fo).
function cooling_tower_fill_at(component::CoolingTowerTLMA, view, point, values)
    air_state = cooling_tower_air_state(component, view, point)
    reference = cooling_tower_reference_K(component, view, point, values[3])
    return cooling_tower_fill(component, values[1], values[2], reference, air_state)
end

cooling_tower_fill_columns(view) = (view.internals[1], view.internals[3], view.internals[9])

function cooling_tower_fill_result(component::CoolingTowerTLMA, view, point)
    return cooling_tower_fill_at(component, view, point, map(column -> point.z[column], cooling_tower_fill_columns(view)))
end

# 기준 유량 (충전재 출구 온도 식의 0 유량 바닥) [kg/s].
const COOLING_TOWER_OUTLET_FLOW_FLOOR = 1e-6
# 수조 출구 동압을 매끄럽게 하는 유량 척도 [kg/s].
const COOLING_TOWER_DRAIN_FLOW_SCALE = 1e-2

"""
    cooling_tower_fill_outlet(component, view, point)

충전재 출구 (ṁ_fo [kg/s], Φ_fo [W], 들어오는 흐름인가)다. ṁ_A1 > 0이면 ṁ_fo = (1 − λ) ṁ_A1 − E,
Φ_fo = (1 − λ) Φ_A1 − Q_c이고, 그 밖에는 0이다 (Simscape 기록: A1 역류는 수조 질량을 줄이지 않는다).
"""
function cooling_tower_fill_outlet(component::CoolingTowerTLMA, view, point)
    columns = view.internals
    inflow = point.z[columns[1]]
    evaporation = point.z[columns[8]]
    if inflow > 0
        pass_fraction = 1 - component.drift_fraction
        outlet_flow = pass_fraction * inflow - evaporation
        outlet_energy = pass_fraction * point.z[columns[2]] - point.z[columns[7]]
        return outlet_flow, outlet_energy, true
    end
    return -evaporation, -point.z[columns[7]], false
end

function evaluate!(residual, jacobian, component::CoolingTowerTLMA, view, point, mode)
    fluid = component.fluid
    columns = view.internals
    air_pressure = max(input(point, view, 2), component.air.minimum_pressure_Pa)
    basin_K = state(point, view, 2)
    outlet_K = point.z[columns[9]]
    inner_K = component.basin ? basin_K : outlet_K
    basin_density = tl_density(fluid, basin_K, air_pressure).value
    inner_state = tl_internal_energy(fluid, inner_K, air_pressure)
    inner_energy = inner_state.value
    inner_slope = inner_state.slope_T

    # 포트 질량·에너지 흐름과 대류.
    for (k, area) in ((1, component.area_A1_m2), (2, component.area_B1_m2))
        mass_port = 2k - 1
        energy_port = 2k
        flow_column = columns[3k - 2]
        energy_column = columns[3k - 1]
        temperature_column = columns[3k]
        mass_flow = point.z[flow_column]
        energy_flow = point.z[energy_column]
        add_flow!(residual, view, mass_port, mass_flow)
        add_flow!(residual, view, energy_port, energy_flow)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)
        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        conductance = port_conductance(fluid, area)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection,
            1.0, mass_flow, energy_flow, point.z[temperature_column], inner_energy, energy_column, temperature_column,
            mass_port, energy_port)
        if !component.basin
            # 수조가 없으면 u_I = u(T_fo)이고 T_fo는 내부 미지수다: ∂/∂T_fo = (∂/∂u_I)(∂u/∂T).
            magnitude = sqrt(mass_flow^2 + 4 * conductance^2)
            outflow = (magnitude - mass_flow) / 2
            add_jacobian!(jacobian, energy_column, columns[9], outflow * inner_slope)
            add_jacobian!(jacobian, temperature_column, columns[9], -2 * conductance * outflow / magnitude * inner_slope)
        end
    end

    # A1: p_A1 = p_air.
    residual[columns[1]] += across(point, view, 1) - air_pressure
    add_jacobian!(jacobian, columns[1], port_node(view, 1), 1.0)

    # 충전재 Q_c, E (기울기는 중앙 차분).
    fill_columns = cooling_tower_fill_columns(view)
    values = collect(map(column -> point.z[column], fill_columns))
    result = cooling_tower_fill_at(component, view, point, values)
    heat_row = columns[7]
    evaporation_row = columns[8]
    residual[heat_row] += point.z[heat_row] - result.heat_W
    residual[evaporation_row] += point.z[evaporation_row] - result.evaporation_kg_s
    add_jacobian!(jacobian, heat_row, heat_row, 1.0)
    add_jacobian!(jacobian, evaporation_row, evaporation_row, 1.0)
    for (j, column) in enumerate(fill_columns)
        if j == 3 && component.basin
            continue
        end
        value = values[j]
        delta = 1e-6 * max(abs(value), j == 1 ? 1e-3 : 1.0)
        values[j] = value + delta
        upper = cooling_tower_fill_at(component, view, point, values)
        values[j] = value - delta
        lower = cooling_tower_fill_at(component, view, point, values)
        values[j] = value
        add_jacobian!(jacobian, heat_row, column, -(upper.heat_W - lower.heat_W) / (2 * delta))
        add_jacobian!(jacobian, evaporation_row, column, -(upper.evaporation_kg_s - lower.evaporation_kg_s) /
            (2 * delta))
    end

    # 충전재 출구 온도: (ṁ_fo + ṁ_0) h(T_fo) − Φ_fo − ṁ_0 h(T_b) = 0.
    outlet_flow, outlet_energy, entering = cooling_tower_fill_outlet(component, view, point)
    pass_fraction = entering ? 1 - component.drift_fraction : 0.0
    outlet_row = columns[9]
    outlet_enthalpy = cooling_tower_liquid_enthalpy(fluid, outlet_K, air_pressure)
    # dh/dT = ∂u/∂T − p (∂ρ/∂T)/ρ².
    outlet_density = tl_density(fluid, outlet_K, air_pressure)
    outlet_slope = tl_internal_energy(fluid, outlet_K, air_pressure).slope_T -
        air_pressure * outlet_density.slope_T / outlet_density.value^2
    floor_flow = COOLING_TOWER_OUTLET_FLOW_FLOOR
    weight = outlet_flow + floor_flow
    residual[outlet_row] += weight * outlet_enthalpy - outlet_energy - floor_flow * cooling_tower_liquid_enthalpy(fluid, basin_K,
        air_pressure)
    add_jacobian!(jacobian, outlet_row, outlet_row, weight * outlet_slope)
    add_jacobian!(jacobian, outlet_row, columns[1], pass_fraction * outlet_enthalpy)
    add_jacobian!(jacobian, outlet_row, evaporation_row, -outlet_enthalpy)
    add_jacobian!(jacobian, outlet_row, columns[2], -pass_fraction)
    add_jacobian!(jacobian, outlet_row, heat_row, 1.0)

    # B1: 수조 압력 또는 (수조 없음) 질량 보존.
    flow_column = columns[4]
    mass_flow = point.z[flow_column]
    if component.basin
        level = state(point, view, 1) / (basin_density * component.basin_area_m2)
        # 나가는 흐름의 동압 ṁ²/(2 ρ A²)는 ṁ₋² = ((√(ṁ² + ṁ_0²) − ṁ)/2)²로 매끄럽게 한다
        # (ṁ = 0에서도 기울기가 있어 수조 질량이 압력으로 묶이지 않는다).
        root = sqrt(mass_flow^2 + COOLING_TOWER_DRAIN_FLOW_SCALE^2)
        outflow = (root - mass_flow) / 2
        outflow_slope = (mass_flow / root - 1) / 2
        area_squared = component.area_B1_m2^2
        equation = across(point, view, 3) - air_pressure - basin_density * component.gravity_m_s2 * level +
            outflow^2 / (2 * basin_density * area_squared)
        flow_slope = outflow * outflow_slope / (basin_density * area_squared)
        residual[flow_column] += equation
        add_jacobian!(jacobian, flow_column, port_node(view, 3), 1.0)
        add_jacobian!(jacobian, flow_column, flow_column, flow_slope)
    else
        residual[flow_column] += mass_flow + outlet_flow
        add_jacobian!(jacobian, flow_column, flow_column, 1.0)
        add_jacobian!(jacobian, flow_column, columns[1], pass_fraction)
        add_jacobian!(jacobian, flow_column, evaporation_row, -1.0)
    end
    return nothing
end

"""
    cooling_tower_basin_rates(component, view, point, pressure)

수조 질량 변화율 [kg/s]과 에너지 유입 [W]이다. 자동 보충이면 보충수 ṁ_mu = max(0, −(ṁ_fo + ṁ_B1))를 T_makeup으로
넣어 질량이 줄지 않게 한다 (Simscape 기록: 수위 유지, 역류로 들어오는 물은 쌓인다). 수동 보충은 입력
(부피 유량 [m³/s], 온도 [K])이다.
"""
function cooling_tower_basin_rates(component::CoolingTowerTLMA, view, point, pressure)
    fluid = component.fluid
    outlet_flow, outlet_energy, _ = cooling_tower_fill_outlet(component, view, point)
    port_flow = outlet_flow + point.z[view.internals[4]]
    port_energy = outlet_energy + point.z[view.internals[5]]
    if component.auto_replenish
        temperature = component.makeup_temperature_K
        makeup = max(-port_flow, 0.0)
    else
        temperature = input(point, view, 6)
        makeup = max(input(point, view, 5), 0.0) * tl_density(fluid, temperature, pressure).value
    end
    makeup_energy = makeup * cooling_tower_liquid_enthalpy(fluid, temperature, pressure)
    return port_flow + makeup, port_energy + makeup_energy
end

function state_derivatives!(dx, component::CoolingTowerTLMA, view, point, mode)
    if !component.basin
        dx[view.states[1]] = 0.0
        dx[view.states[2]] = 0.0
        return nothing
    end
    fluid = component.fluid
    pressure = max(input(point, view, 2), component.air.minimum_pressure_Pa)
    mass = state(point, view, 1)
    basin_K = state(point, view, 2)
    mass_rate, energy_rate = cooling_tower_basin_rates(component, view, point, pressure)
    inner = tl_internal_energy(fluid, basin_K, pressure)
    enthalpy = inner.value + pressure / tl_density(fluid, basin_K, pressure).value
    # M (∂u/∂T) Ṫ = ΣΦ − h Σṁ.
    dx[view.states[1]] = mass_rate
    dx[view.states[2]] = (energy_rate - enthalpy * mass_rate) / (max(mass, 1e-6) * inner.slope_T)
    return nothing
end

function component_outputs!(y, component::CoolingTowerTLMA, view, point, mode)
    result = cooling_tower_fill_result(component, view, point)
    air_state = cooling_tower_air_state(component, view, point)
    y[view.outputs[1]] = result.output_heat_W
    y[view.outputs[2]] = result.evaporation_kg_s
    y[view.outputs[3]] = component.nominal_fan_power_W *
        (air_state.volumetric / component.nominal_air_volumetric_flow_m3_s)^3
    pressure = air_state.pressure
    density = tl_density(component.fluid, state(point, view, 2), pressure).value
    y[view.outputs[4]] = component.basin ? state(point, view, 1) / (density * component.basin_area_m2) : 0.0
    return nothing
end
