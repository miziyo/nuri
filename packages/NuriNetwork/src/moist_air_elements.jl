# 습공기 분야의 기본 요소: 저장조, 막음, 무한 저항, 유동 저항, 국부 조임, 일정 부피 체적실.
# 미량 기체와 물방울이 없는 기본 사양이다 (명세 059e1). 식은 Simscape R2026a 습공기 블록과 같은 해를 갖는다.

# 습도 지정의 이름.
const MOIST_AIR_HUMIDITY_SPECS = (:relative_humidity, :specific_humidity, :mole_fraction, :humidity_ratio,
    :wet_bulb_temperature)

# 습도 지정값 검사: 습구 온도는 양수 [K], 나머지는 0 이상.
function moist_air_humidity_value(value, spec)
    parameter = liquid_parameter(value, :humidity_value)
    if spec === :wet_bulb_temperature
        if parameter <= 0
            throw(ArgumentError("wet bulb temperature must be positive"))
        end
        return parameter
    end
    if parameter < 0
        throw(ArgumentError("humidity value must not be negative"))
    end
    return parameter
end

"""
    ReservoirMA(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        temperature_spec=:atmospheric, reservoir_temperature_K=293.15, temperature_input=false,
        humidity_spec=:relative_humidity, humidity_value=0.5, humidity_input=false,
        saturation_humidity=1, area_m2=0.01)

포트 A의 무한 저장조다. 저장조 상태는 p_I = clamp(p, p_min, p_max), T_I = clamp(T, T_min, T_max),
x_w,I = `moist_air_specific_humidity`(p_I, T_I, 지정, 값; RH_ws)다. 압력과 온도는 대기값, 지정값, 입력 중 하나다.
습도 지정은 `:relative_humidity`, `:specific_humidity`, `:mole_fraction`, `:humidity_ratio`,
`:wet_bulb_temperature` [K]이고 값은 상수 또는 입력이다. 입력 순서는 (압력, 온도, 습도)다.
식: p_A = p_I, 포트 대류 (ht_I = h_I + (R_I T_I/p_I)|R_I T_I/p_I|(ṁ/S)²/2, 나가는 비습도 x_w,I).
내부 미지수: (1) ṁ, (2) Φ, (3) ṁ_w.
검사: 지정 압력과 온도 > 0, RH_ws > 0, 면적 > 0.
"""
struct ReservoirMA <: Component
    pressure_spec::Symbol
    reservoir_pressure_Pa::Float64
    pressure_input::Bool
    temperature_spec::Symbol
    reservoir_temperature_K::Float64
    temperature_input::Bool
    humidity_spec::Symbol
    humidity_value::Float64
    humidity_input::Bool
    saturation_humidity::Float64
    area_m2::Float64
    air::MoistAirProperties
end

function ReservoirMA(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        temperature_spec=:atmospheric, reservoir_temperature_K=293.15, temperature_input=false,
        humidity_spec=:relative_humidity, humidity_value=0.5, humidity_input=false, saturation_humidity=1,
        area_m2=0.01)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:atmospheric, :specified))
    reservoir_pressure_Pa = positive_liquid_parameter(reservoir_pressure_Pa, :reservoir_pressure_Pa)
    pressure_input = liquid_flag(pressure_input, :pressure_input)
    temperature_spec = liquid_choice(temperature_spec, :temperature_spec, (:atmospheric, :specified))
    reservoir_temperature_K = positive_liquid_parameter(reservoir_temperature_K, :reservoir_temperature_K)
    temperature_input = liquid_flag(temperature_input, :temperature_input)
    humidity_spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    humidity_value = moist_air_humidity_value(humidity_value, humidity_spec)
    humidity_input = liquid_flag(humidity_input, :humidity_input)
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    return ReservoirMA(pressure_spec, reservoir_pressure_Pa, pressure_input, temperature_spec,
        reservoir_temperature_K, temperature_input, humidity_spec, humidity_value, humidity_input,
        saturation_humidity, area_m2, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::ReservoirMA, port_parameters)
    return ReservoirMA(component.pressure_spec, component.reservoir_pressure_Pa, component.pressure_input,
        component.temperature_spec, component.reservoir_temperature_K, component.temperature_input,
        component.humidity_spec, component.humidity_value, component.humidity_input, component.saturation_humidity,
        component.area_m2, port_parameters[1])
end

port_domains(::ReservoirMA) = MOIST_AIR_PORT
port_node_suffixes(::ReservoirMA) = MOIST_AIR_PORT_SUFFIXES
component_internals(::ReservoirMA) = 3
component_inputs(component::ReservoirMA) =
    Int(component.pressure_input) + Int(component.temperature_input) + Int(component.humidity_input)
is_linear(::ReservoirMA) = false
initial_internals(::ReservoirMA) = [0.0, 0.0, 0.0]

function limit_newton_step!(::ReservoirMA, view, p, step)
    clip_moist_air_port_steps!(step, view, 1)
    return nothing
end

"""
    reservoir_ma_state(component, view, point) -> (p_I [Pa], T_I [K], x_w,I)

저장조 상태를 매개변수와 입력에서 계산한다.
"""
function reservoir_ma_state(component::ReservoirMA, view, point)
    air = component.air
    next_input = 1
    if component.pressure_input
        pressure_Pa = input(point, view, next_input)
        next_input += 1
    elseif component.pressure_spec === :atmospheric
        pressure_Pa = air.atmospheric_pressure_Pa
    else
        pressure_Pa = component.reservoir_pressure_Pa
    end
    if component.temperature_input
        temperature_K = input(point, view, next_input)
        next_input += 1
    elseif component.temperature_spec === :atmospheric
        temperature_K = air.atmospheric_temperature_K
    else
        temperature_K = component.reservoir_temperature_K
    end
    if component.humidity_input
        humidity_value = input(point, view, next_input)
    else
        humidity_value = component.humidity_value
    end
    pressure_Pa = clamp(pressure_Pa, air.minimum_pressure_Pa, air.maximum_pressure_Pa)
    temperature_K = clamp(temperature_K, air.minimum_temperature_K, air.maximum_temperature_K)
    humidity = moist_air_specific_humidity(air, pressure_Pa, temperature_K, component.humidity_spec,
        humidity_value; saturation_humidity=component.saturation_humidity)
    return pressure_Pa, temperature_K, humidity
end

@inline function evaluate!(residual, jacobian, component::ReservoirMA, view, point, mode)
    air = component.air
    reservoir_pressure_Pa, reservoir_temperature_K, reservoir_humidity = reservoir_ma_state(component, view, point)
    columns = gas_local_columns(view, Val(3), Val(3))
    pressure, temperature, humidity, mass_flow, energy_flow, vapor_flow =
        seed_duals(gas_local_values(point, view, Val(3), Val(3)))

    # 절점 보존식: ṁ_A, Φ_A, ṁ_w,A.
    for k in 1:3
        add_flow!(residual, view, k, internal(point, view, k))
        add_jacobian!(jacobian, port_node(view, k), view.internals[k], 1.0)
    end

    # 식 1: p_A − p_I = 0.
    pressure_equation = pressure - reservoir_pressure_Pa
    # 식 2, 3: 포트 대류. 저장조 안의 전엔탈피는 포트 유량의 운동 에너지 항을 더한다.
    inner_total_enthalpy = moist_air_inner_total_enthalpy(air, reservoir_pressure_Pa, reservoir_temperature_K,
        reservoir_humidity, mass_flow, component.area_m2)
    inner_humidity = moist_air_fraction(reservoir_humidity)
    energy_equation, vapor_equation = moist_air_port_convection(air, component.area_m2, pressure, temperature,
        humidity, mass_flow, energy_flow, vapor_flow, inner_total_enthalpy, inner_humidity)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (pressure_equation, energy_equation, vapor_equation))
    return nothing
end

"""
    CapMA()

포트 A를 막는다. 질량, 에너지, 수증기 유량은 0이다.
"""
struct CapMA <: Component end

port_domains(::CapMA) = MOIST_AIR_PORT
port_node_suffixes(::CapMA) = MOIST_AIR_PORT_SUFFIXES
evaluate!(residual, jacobian, ::CapMA, view, point, mode) = nothing

"""
    InfiniteFlowResistanceMA()

포트 A와 B 사이에 질량, 에너지, 수증기 유량이 0이다.
"""
struct InfiniteFlowResistanceMA <: Component end

port_domains(::InfiniteFlowResistanceMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::InfiniteFlowResistanceMA) = MOIST_AIR_TWO_PORT_SUFFIXES
evaluate!(residual, jacobian, ::InfiniteFlowResistanceMA, view, point, mode) = nothing

"""
    FlowResistanceMA(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0,
        area_m2=0.01, laminar_fraction=1e-3)

A에서 B로 흐르는 질량 유량 ṁ에 대해
- ρ_nom = 0: p_A − p_B = K₂ ṁ √(ṁ² + ṁ_lam²), K₂ = Δp_nom/ṁ_nom²,
- ρ_nom > 0: p_A − p_B = K₁ ṁ √((ṁ v_in)² + (ṁ_lam v̄)²), K₁ = Δp_nom ρ_nom/ṁ_nom²다.
v = R(x_w) T/p는 절점의 비체적, v_in은 들어오는 쪽 (ṁ > 0이면 A), v̄ = (v_A + v_B)/2, ṁ_lam = (층류 비) ṁ_nom이다.
해에서 ṁ의 부호는 p_A − p_B의 부호이므로 들어오는 쪽은 압력 차의 부호로 고르고 유량 법칙은 역함수 꼴 ṁ = g(Δp)로 푼다.
두 포트 대류가 ht_I와 x_w,I를 함께 쓰고 Φ_A + Φ_B = 0, ṁ_w,A + ṁ_w,B = 0이다.
내부 미지수: (1) ṁ, (2) Φ, (3) ṁ_w, (4) ht_I, (5) x_w,I.
검사: Δp_nom, ṁ_nom, 면적, 층류 비 > 0, ρ_nom ≥ 0.
"""
struct FlowResistanceMA <: Component
    nominal_pressure_drop_Pa::Float64
    nominal_mass_flow_kg_s::Float64
    nominal_density_kg_m3::Float64
    laminar_mass_flow_kg_s::Float64
    area_m2::Float64
    air::MoistAirProperties
end

function FlowResistanceMA(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0,
        area_m2=0.01, laminar_fraction=1e-3)
    nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
    nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    nominal_density_kg_m3 = liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    if nominal_density_kg_m3 < 0
        throw(ArgumentError("nominal_density_kg_m3 must be zero or positive"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
    return FlowResistanceMA(nominal_pressure_drop_Pa, nominal_mass_flow_kg_s, nominal_density_kg_m3,
        laminar_fraction * nominal_mass_flow_kg_s, area_m2, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::FlowResistanceMA, port_parameters)
    return FlowResistanceMA(component.nominal_pressure_drop_Pa, component.nominal_mass_flow_kg_s,
        component.nominal_density_kg_m3, component.laminar_mass_flow_kg_s, component.area_m2, port_parameters[1])
end

port_domains(::FlowResistanceMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::FlowResistanceMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(::FlowResistanceMA) = 5
limit_newton_step!(component::FlowResistanceMA, view, p, step) = limit_moist_air_two_port_step!(step, component.air, view)
is_linear(::FlowResistanceMA) = false
initial_internals(component::FlowResistanceMA) = moist_air_two_port_start(component.air)

"""
    moist_air_resistance_flow(component, air, p_a, T_a, x_a, p_b, T_b, x_b)

공칭값으로 정한 압력 법칙 (`FlowResistanceMA`)의 역함수 ṁ = g(p_A − p_B) [kg/s]다. 유동 저항과 수분 분리기가 함께 쓴다.
"""
@inline function moist_air_resistance_flow(component, air, p_a, T_a, x_a, p_b, T_b, x_b)
    pressure_drop = p_a - p_b
    nominal_flow_squared = component.nominal_mass_flow_kg_s^2
    if component.nominal_density_kg_m3 <= 0
        coefficient = component.nominal_pressure_drop_Pa / nominal_flow_squared
        return inverse_quadratic_value(pressure_drop, coefficient, component.laminar_mass_flow_kg_s)
    end
    # 절점의 비체적 v = R T/p.
    volume_a = moist_air_gas_constant(air, x_a) * T_a / p_a
    volume_b = moist_air_gas_constant(air, x_b) * T_b / p_b
    average_volume = (volume_a + volume_b) / 2
    inflow_volume = pressure_drop >= 0 ? volume_a : volume_b
    # Δp = K₁ v_in ṁ √(ṁ² + (ṁ_lam v̄/v_in)²).
    coefficient = component.nominal_pressure_drop_Pa * component.nominal_density_kg_m3 / nominal_flow_squared *
        inflow_volume
    scale = component.laminar_mass_flow_kg_s * average_volume / inflow_volume
    return inverse_quadratic_value(pressure_drop, coefficient, scale)
end

@inline function evaluate!(residual, jacobian, component::FlowResistanceMA, view, point, mode)
    air = component.air
    add_moist_air_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(5))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(5)))
    # 식 1: 유량 법칙의 역함수 꼴 ṁ − g(p_A − p_B) = 0.
    flow_equation = variables[7] - moist_air_resistance_flow(component, air, variables[1], variables[2], variables[3],
        variables[4], variables[5], variables[6])
    # 식 2~5: 두 포트의 대류 (ht_I, x_w,I 공유).
    energy_a, vapor_a, energy_b, vapor_b = moist_air_two_port_convection(air, component.area_m2, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, energy_a, vapor_a, energy_b, vapor_b))
    return nothing
end

# 국부 조임의 막힘 유량 허용 비 (Simscape 습공기 choked_tol).
const MOIST_AIR_CHOKED_TOLERANCE = 0.05

"""
    LocalRestrictionMA(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999)

막힘 흐름이 있는 국부 조임 (Simscape Local Restriction (MA)와 같은 식). 조임 면적 S_R, 포트 면적 S, r = S_R/S,
조임의 압력 p_R, 온도 T_R, x_w = x_w,I (두 포트 대류가 공유), R = R(x_w), ρ_R = p_R/(R T_R)일 때
- 문턱: p̄ = (p_A + p_B)/2, Δp_lam = p̄ (1 − B_lam), K_lam = (1 − r)²,
  K_tur,AB = (1 + r)(1 − r ρ_R/ρ_A) − 2r (1 − r ρ_R/ρ_B) (ρ_R/ρ_A = (p_R/p_A)(T_A/T_R), B → A는 바꿈),
- K_dp = blend(Δp_lam K_lam, |Δp| max(K_tur, K_lam), 0, Δp_lam, |Δp|) (Δp = p_A − p_B),
- 막히지 않은 유량 ṁ_un = C_d Δp S_R √|2ρ_R/K_dp|, 막힌 유량 ṁ_ch = C_d S_R √(p_R² γ_R/(R T_R)), γ_R = c_p,R/(c_p,R − R),
- ṁ = blend(ṁ_un, ṁ_ch, 0.95 ṁ_ch, ṁ_ch, ṁ_un) (ṁ_un ≥ 0, 반대 방향은 부호를 바꿈),
- 압력 회복: p_R = p_in − (ṁ/(C_d S_R))²/(2ρ_R) (1 + r)(1 − r ρ_R/ρ_in), p_in = blend(p_B, p_A, −Δp_lam, Δp_lam, Δp),
- 전엔탈피: ht_I = h(T_A) + (R T_A/p_A)|R T_A/p_A|(ṁ/(C_d S))²/2 = (B 같은 꼴) = h(T_R) + (R T_R/p_R)|…|(ṁ/(C_d S_R))²/2.
해에서 ṁ의 부호는 Δp의 부호이므로 갈래는 Δp의 부호로 고른다. 엔탈피 꼴 식은 c_p,a,atm으로 나누어 행 단위를 K로 둔다.
Newton 반복 중 p̄ ≤ 0이면 Δp_lam에 p̄ 대신 p_min을 쓴다. `:variable`은 입력 u [m²]로 S_R = clamp(u, S_min, S_max)다.
내부 미지수: (1) ṁ, (2) Φ, (3) ṁ_w, (4) ht_I, (5) x_w,I, (6) p_R, (7) T_R, (8) T_A, (9) T_B.
검사: S, C_d > 0, 0 < B_lam < 1; 고정 0 < S_R < S; 가변 0 < S_min ≤ S_max < S.
"""
struct LocalRestrictionMA <: Component
    variable_area::Bool
    restriction_area_m2::Float64
    minimum_area_m2::Float64
    maximum_area_m2::Float64
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_pressure_ratio::Float64
    air::MoistAirProperties
    # 참이면 유량 식이 밸브 블록의 이상 노즐 식 (`nozzle_valve_flow`)이다. 밸브 작업 폴더만 켠다.
    nozzle_flow::Bool
end

function LocalRestrictionMA(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999)
    # 매개변수 검사는 기체 국부 조임과 같다.
    gas_version = LocalRestrictionG(; restriction_type, restriction_area_m2, minimum_area_m2, maximum_area_m2,
        area_m2, discharge_coefficient, laminar_pressure_ratio)
    return LocalRestrictionMA(gas_version.variable_area, gas_version.restriction_area_m2,
        gas_version.minimum_area_m2, gas_version.maximum_area_m2, gas_version.area_m2,
        gas_version.discharge_coefficient, gas_version.laminar_pressure_ratio, DEFAULT_MOIST_AIR, false)
end

function with_domain_parameters(component::LocalRestrictionMA, port_parameters)
    return LocalRestrictionMA(component.variable_area, component.restriction_area_m2, component.minimum_area_m2,
        component.maximum_area_m2, component.area_m2, component.discharge_coefficient,
        component.laminar_pressure_ratio, port_parameters[1], component.nozzle_flow)
end

port_domains(::LocalRestrictionMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::LocalRestrictionMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(::LocalRestrictionMA) = 9
component_inputs(component::LocalRestrictionMA) = component.variable_area ? 1 : 0
is_linear(::LocalRestrictionMA) = false

function initial_internals(component::LocalRestrictionMA)
    air = component.air
    temperature_K = air.atmospheric_temperature_K
    return [moist_air_two_port_start(air); air.atmospheric_pressure_Pa; temperature_K; temperature_K; temperature_K]
end

function limit_newton_step!(component::LocalRestrictionMA, view, p, step)
    limit_moist_air_two_port_step!(step, component.air, view)
    for k in 7:9
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::LocalRestrictionMA, view, p, step)

Newton 갱신 z ← z − s Δz의 걸음 비율 s다. 다음이 되도록 s를 줄인다.
- 조임 압력: p_R − s Δp_R ≥ p_R/5.
- 유량: |ṁ − s Δṁ| ≤ max(2 ṁ_ref, 2|ṁ|), ṁ_ref = C_d S_max p_R √(1.4/(R T_R)) (최대 면적의 막힘 유량 근사).
- 유량 부호가 바뀌면 |ṁ − s Δṁ| ≤ |ṁ|.
면적이 압력으로 바뀌는 밸브에서 닫힌 면적으로 선형화한 첫 걸음이 유량을 반대 부호로 크게 보내면
조임 압력 식이 발산하기 때문이다 (작업 175). 걸음 방향과 해는 바뀌지 않는다.
"""
@inline newton_step_scale(component::LocalRestrictionMA, view, p, step) =
    restriction_step_scale(component, component.air, view, p, step, internal(p, view, 5), 6, 7)

# 걸음 비율의 계산. x는 부품 안의 조성, pressure_index와 temperature_index는 p_R과 T_R의 내부 미지수 번호다.
@inline function restriction_step_scale(component, air, view, p, step, x, pressure_index, temperature_index)
    scale = 1.0
    pressure = internal(p, view, pressure_index)
    pressure_step = step[view.internals[pressure_index]]
    if pressure > 0 && pressure_step > 0.8 * pressure
        scale = min(scale, 0.8 * pressure / pressure_step)
    end
    flow = internal(p, view, 1)
    flow_step = step[view.internals[1]]
    if flow_step == 0
        return scale
    end
    largest_m2 = component.variable_area ? component.maximum_area_m2 : component.restriction_area_m2
    gas_constant = moist_air_gas_constant(air, x)
    reference_flow = component.discharge_coefficient * largest_m2 * max(abs(pressure), air.minimum_pressure_Pa) *
        sqrt(1.4 / (gas_constant * max(internal(p, view, temperature_index), 1.0)))
    flow_limit = max(2 * reference_flow, 2 * abs(flow))
    next_flow = flow - flow_step
    if abs(next_flow) > flow_limit
        target = next_flow > 0 ? flow_limit : -flow_limit
        scale = min(scale, (flow - target) / flow_step)
    end
    next_flow = flow - scale * flow_step
    if next_flow * flow < 0 && abs(next_flow) > abs(flow)
        scale = min(scale, 2 * flow / flow_step)
    end
    return scale
end

# 조임 면적 S_R [m²] (고정 또는 입력을 자른 값).
function restriction_area(component::LocalRestrictionMA, view, point)
    if component.variable_area
        return clamp(input(point, view, 1), component.minimum_area_m2, component.maximum_area_m2)
    end
    return component.restriction_area_m2
end

"""
    moist_air_restriction_equations(component, air, restriction_m2, p_a, p_b, mass_flow, ht_I, x, p_R, T_R, T_a, T_b)

국부 조임의 유량, 조임 압력, 전엔탈피 식 다섯 (조임, 포트 A, 포트 B)의 잔차다 (식은 `LocalRestrictionMA`).
x는 부품 안의 조성 (비습도 x_w,I 또는 혼합 조성)이다.
"""
@inline function moist_air_restriction_equations(component, air, restriction_m2, pressure_a, pressure_b, mass_flow,
        inner_total_enthalpy, humidity, restriction_pressure, restriction_temperature, temperature_a, temperature_b)
    port_area_m2 = component.area_m2
    discharge = component.discharge_coefficient
    area_ratio = restriction_m2 / port_area_m2
    gas_constant = moist_air_gas_constant(air, humidity)
    pressure_drop = pressure_a - pressure_b
    forward = dual_value(pressure_drop) >= 0

    # 층류 문턱.
    average_pressure = (pressure_a + pressure_b) / 2
    if average_pressure <= 0
        average_pressure = air.minimum_pressure_Pa + zero(average_pressure)
    end
    laminar_drop = average_pressure * (1 - component.laminar_pressure_ratio)
    laminar_coefficient = (1 - area_ratio)^2

    # 조임의 밀도와 밀도 비.
    restriction_density = restriction_pressure / (gas_constant * restriction_temperature)
    density_ratio_a = (restriction_pressure / pressure_a) * (temperature_a / restriction_temperature)
    density_ratio_b = (restriction_pressure / pressure_b) * (temperature_b / restriction_temperature)
    if forward
        turbulent = (1 + area_ratio) * (1 - density_ratio_a * area_ratio) -
            2 * area_ratio * (1 - density_ratio_b * area_ratio)
        inflow_density_ratio = density_ratio_a
    else
        turbulent = (1 + area_ratio) * (1 - density_ratio_b * area_ratio) -
            2 * area_ratio * (1 - density_ratio_a * area_ratio)
        inflow_density_ratio = density_ratio_b
    end
    if turbulent < laminar_coefficient
        turbulent = laminar_coefficient + zero(turbulent)
    end
    drop_magnitude = forward ? pressure_drop : -pressure_drop
    loss_product = smooth_blend(laminar_drop * laminar_coefficient, drop_magnitude * turbulent, 0.0 * laminar_drop,
        laminar_drop, drop_magnitude)

    # 막히지 않은 유량과 막힌 유량.
    unchoked_flow = discharge * pressure_drop * restriction_m2 * sqrt(abs(2 * restriction_density / loss_product))
    restriction_heat = moist_air_specific_heat(air, restriction_temperature, humidity)
    heat_ratio = restriction_heat / (restriction_heat - gas_constant)
    choked_flow = discharge * restriction_m2 *
        sqrt(abs(restriction_pressure^2 * heat_ratio / gas_constant / restriction_temperature))
    lower = (1 - MOIST_AIR_CHOKED_TOLERANCE) * choked_flow
    if dual_value(unchoked_flow) >= 0
        blended_flow = smooth_blend(unchoked_flow, choked_flow, lower, choked_flow, unchoked_flow)
    else
        blended_flow = smooth_blend(unchoked_flow, -choked_flow, lower, choked_flow, -unchoked_flow)
    end
    # 식 1: ṁ = blend(…).
    flow_equation = mass_flow - blended_flow
    if component.nozzle_flow
        # 밸브 블록: 이상 노즐 유량 식. γ는 두 포트의 평균 온도와 블록의 습도로 구한다 (Simscape 기록에서 찾은 꼴, 작업 175b).
        average_heat = moist_air_specific_heat(air, (temperature_a + temperature_b) / 2, humidity)
        flow_equation = mass_flow - nozzle_valve_flow(pressure_a, pressure_b, pressure_a / (gas_constant * temperature_a),
            pressure_b / (gas_constant * temperature_b), dual_value(average_heat / (average_heat - gas_constant)), restriction_m2,
            port_area_m2, discharge, component.laminar_pressure_ratio)
    end

    # 식 6: 조임 압력. 들어오는 쪽 압력과 조임 안의 동압 회복.
    inlet_pressure = smooth_blend(pressure_b, pressure_a, -laminar_drop, laminar_drop, pressure_drop)
    recovery = (mass_flow / discharge / restriction_m2)^2 / 2 / restriction_density * (1 + area_ratio) *
        (1 - inflow_density_ratio * area_ratio)
    if dual_value(pressure_drop) == 0
        recovery = zero(recovery)
    end
    restriction_equation = restriction_pressure - (inlet_pressure - recovery)
    if component.nozzle_flow
        # 밸브 블록의 조임 압력은 유량에 쓰지 않는다 (기체 국부 조임과 같은 까닭으로 p_R = p_in).
        restriction_equation = restriction_pressure - inlet_pressure
    end

    # 식 7~9: 전엔탈피 (행 단위 K).
    scale = moist_air_enthalpy_scale(air)
    # 밸브 블록의 포트 속도는 유량 계수로 나누지 않는다 (기체 국부 조임과 같다).
    port_flow_area = component.nozzle_flow ? port_area_m2 : discharge * port_area_m2
    restriction_flow_area = discharge * restriction_m2
    enthalpy_r = moist_air_inner_total_enthalpy(air, restriction_pressure, restriction_temperature, humidity,
        mass_flow, restriction_flow_area)
    enthalpy_a = moist_air_inner_total_enthalpy(air, pressure_a, temperature_a, humidity, mass_flow, port_flow_area)
    enthalpy_b = moist_air_inner_total_enthalpy(air, pressure_b, temperature_b, humidity, mass_flow, port_flow_area)
    restriction_enthalpy_equation = (inner_total_enthalpy - enthalpy_r) / scale
    port_enthalpy_a = (inner_total_enthalpy - enthalpy_a) / scale
    port_enthalpy_b = (inner_total_enthalpy - enthalpy_b) / scale
    return flow_equation, restriction_equation, restriction_enthalpy_equation, port_enthalpy_a, port_enthalpy_b
end

@inline function evaluate!(residual, jacobian, component::LocalRestrictionMA, view, point, mode)
    air = component.air
    add_moist_air_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(9))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(9)))
    flow_equation, restriction_equation, restriction_enthalpy_equation, port_enthalpy_a, port_enthalpy_b =
        moist_air_restriction_equations(component, air, restriction_area(component, view, point), variables[1],
            variables[4], variables[7], variables[10], variables[11], variables[12], variables[13], variables[14],
            variables[15])
    # 식 2~5: 두 포트의 대류.
    energy_a, vapor_a, energy_b, vapor_b = moist_air_two_port_convection(air, component.area_m2, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, energy_a, vapor_a, energy_b, vapor_b, restriction_equation, restriction_enthalpy_equation,
            port_enthalpy_a, port_enthalpy_b))
    return nothing
end

"""
    ConstantVolumeChamberMA(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01, area_C_m2=0.01,
        area_D_m2=0.01, saturation_humidity=1, condensation_time_constant_s=1e-3, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5,
        moisture_trace_gas_source=:none, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15,
        trace_gas_mass_flow_kg_s=0, trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)

포트 1~4개와 열 포트 H가 있는 일정 부피 V의 습공기 체적실이다. 상태는 p, T, x_w다.
R = R(x_w), ρ = p/(R T), c_p = c_p(T, x_w), u_a = h_a − R_a T, u_w = h_w − R_w T, h_d = h_w − h_w_vap일 때
- 포화: p_ws_ratio = p/p_ws(T), x_ws = R_a/(R_a + R_w (p_ws_ratio/RH_ws − 1)) (p_ws_ratio ≥ RH_ws), 아니면 1,
- 응결: ṁ_cond = blend(0, x_w − x_ws, 0, 0.01 x_ws, x_w − x_ws) ρ V/τ_cond,
- 합: ṁ_tot = Σṁ + ṁ_w,S − ṁ_cond, ṁ_w,tot = Σṁ_w + ṁ_w,S − ṁ_cond, Φ_tot = ΣΦ + Q_H + Φ_S − ṁ_cond h_d,
- 질량: (ṗ − Ṫ p/T) V/(R T) − R_a/R ṁ_tot + (R_a − R_w)/R ṁ_w,tot = 0,
- 에너지: Ṫ (c_p/R − 1) p V/T + u_a ṁ_tot + (u_w − u_a) ṁ_w,tot = Φ_tot,
- 수증기: ẋ_w ρ V + x_w ṁ_tot = ṁ_w,tot.
포트마다 p_port = p, 포트 대류 (ht_I = h + (R T/p)|R T/p|(ṁ/S)²/2, x_w,I = clamp(x_w, 0, 1)). 열 포트 T_H = T.
습기 원천 (`moisture_trace_gas_source`, `ChamberMoistureSource`의 매개변수):
- `:none`: ṁ_w,S = Φ_S = 0.
- `:constant`: (ṁ_w,S, Φ_S) = `chamber_constant_moisture_inflow` (체적실 안의 상수 원천, T_atm은 물성의 값).
- `:controlled`: 열 포트 뒤에 S 포트 (절점 `s`, `s#W`)를 더한다. T_S = T, x_w,S = x_w이고
  ṁ_w,S, Φ_S는 S 포트에서 들어오는 내부 미지수다.
출력: (1) W = ṁ_cond [kg/s], (2~10) F = [p, T, RH, x_w, y_w, HR, 0, 0, 0] (y_w = x_w R_w/R, RH = y_w p_ws_ratio,
HR = (1 − x_ag)/x_ag, x_ag = `dry_air_mass_fraction`(x_w)).
시작 비습도는 `moist_air_specific_humidity`(p₀, T₀, 지정, 값; RH_ws)다.
내부 미지수: 포트마다 (ṁ, Φ, ṁ_w), 다음에 Q_H, `:controlled`이면 Φ_S, ṁ_w,S.
검사: V, 면적, RH_ws, τ_cond, 시작 압력과 온도 > 0, 포트 수 1~4.
"""
struct ConstantVolumeChamberMA <: Component
    volume_m3::Float64
    areas_m2::Vector{Float64}
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    moisture_source::ChamberMoistureSource
    air::MoistAirProperties
end

function ConstantVolumeChamberMA(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01, area_C_m2=0.01,
        area_D_m2=0.01, saturation_humidity=1, condensation_time_constant_s=1e-3, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5,
        moisture_trace_gas_source=:none, moisture_source_spec=:water_vapor, vapor_from_liquid=false,
        moisture_mass_flow_kg_s=0, moisture_temperature_spec=:atmospheric, moisture_temperature_K=293.15,
        trace_gas_mass_flow_kg_s=0, trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)
    volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    if !isa(port_count, Integer) || port_count < 1 || port_count > 4
        throw(ArgumentError("port_count must be 1, 2, 3 or 4"))
    end
    all_areas = (
        positive_liquid_parameter(area_A_m2, :area_A_m2),
        positive_liquid_parameter(area_B_m2, :area_B_m2),
        positive_liquid_parameter(area_C_m2, :area_C_m2),
        positive_liquid_parameter(area_D_m2, :area_D_m2),
    )
    areas = collect(all_areas[1:port_count])
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    condensation_time_constant_s =
        positive_liquid_parameter(condensation_time_constant_s, :condensation_time_constant_s)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    humidity_spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    initial_humidity = moist_air_humidity_value(initial_humidity, humidity_spec)
    moisture_source = ChamberMoistureSource(; mode=moisture_trace_gas_source, moisture_source_spec, vapor_from_liquid,
        moisture_mass_flow_kg_s, moisture_temperature_spec, moisture_temperature_K, trace_gas_mass_flow_kg_s,
        trace_gas_temperature_spec, trace_gas_temperature_K)
    return ConstantVolumeChamberMA(volume_m3, areas, saturation_humidity, condensation_time_constant_s,
        initial_pressure_Pa, initial_temperature_K, humidity_spec, initial_humidity, moisture_source,
        DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::ConstantVolumeChamberMA, port_parameters)
    return ConstantVolumeChamberMA(component.volume_m3, component.areas_m2, component.saturation_humidity,
        component.condensation_time_constant_s, component.initial_pressure_Pa, component.initial_temperature_K,
        component.humidity_spec, component.initial_humidity, component.moisture_source, port_parameters[1])
end

chamber_port_count(component::ConstantVolumeChamberMA) = length(component.areas_m2)

# `:controlled` 습기 원천이면 열 포트 뒤에 S 포트가 있다.
chamber_has_source_port(component::ConstantVolumeChamberMA) = component.moisture_source.mode === :controlled

function port_domains(component::ConstantVolumeChamberMA)
    ports = ntuple(i -> MOIST_AIR_PORT[mod1(i, 3)], 3 * chamber_port_count(component))
    if chamber_has_source_port(component)
        return (ports..., Thermal, MOIST_AIR_SOURCE_PORT...)
    end
    return (ports..., Thermal)
end

function port_node_suffixes(component::ConstantVolumeChamberMA)
    suffixes = ntuple(i -> MOIST_AIR_PORT_SUFFIXES[mod1(i, 3)], 3 * chamber_port_count(component))
    if chamber_has_source_port(component)
        return (suffixes..., "", MOIST_AIR_SOURCE_PORT_SUFFIXES...)
    end
    return (suffixes..., "")
end

component_states(::ConstantVolumeChamberMA) = 3

function component_internals(component::ConstantVolumeChamberMA)
    if chamber_has_source_port(component)
        return 3 * chamber_port_count(component) + 3
    end
    return 3 * chamber_port_count(component) + 1
end
component_outputs(::ConstantVolumeChamberMA) = 10
has_state_dependent_coefficients(::ConstantVolumeChamberMA) = true
is_linear(::ConstantVolumeChamberMA) = false

function initial_states(component::ConstantVolumeChamberMA)
    humidity = moist_air_specific_humidity(component.air, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    return [component.initial_pressure_Pa, component.initial_temperature_K, humidity]
end

initial_internals(component::ConstantVolumeChamberMA) = zeros(component_internals(component))

function limit_newton_step!(component::ConstantVolumeChamberMA, view, p, step)
    clip_moist_air_port_steps!(step, view, chamber_port_count(component))
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ConstantVolumeChamberMA, view, point, mode)
    air = component.air
    chamber_pressure_Pa = state(point, view, 1)
    chamber_temperature_K = state(point, view, 2)
    chamber_humidity = state(point, view, 3)
    inner_humidity = moist_air_fraction(chamber_humidity)
    internals = view.internals
    for k in 1:chamber_port_count(component)
        pressure_port = 3 * k - 2
        energy_port = 3 * k - 1
        water_port = 3 * k
        flow_column = internals[3 * k - 2]
        energy_column = internals[3 * k - 1]
        vapor_column = internals[3 * k]
        columns = (port_node(view, pressure_port), port_node(view, energy_port), port_node(view, water_port),
            flow_column, energy_column, vapor_column)
        values = (across(point, view, pressure_port), across(point, view, energy_port),
            across(point, view, water_port), point.z[flow_column], point.z[energy_column], point.z[vapor_column])
        pressure, temperature, humidity, mass_flow, energy_flow, vapor_flow = seed_duals(values)

        add_flow!(residual, view, pressure_port, mass_flow.value)
        add_flow!(residual, view, energy_port, energy_flow.value)
        add_flow!(residual, view, water_port, vapor_flow.value)
        add_jacobian!(jacobian, port_node(view, pressure_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)
        add_jacobian!(jacobian, port_node(view, water_port), vapor_column, 1.0)

        # 포트 압력 = 체적실 압력.
        pressure_equation = pressure - chamber_pressure_Pa
        # 포트 대류: 체적실 전엔탈피는 포트 유량의 운동 에너지 항을 더한다.
        area_m2 = component.areas_m2[k]
        inner_total_enthalpy = moist_air_inner_total_enthalpy(air, chamber_pressure_Pa, chamber_temperature_K,
            chamber_humidity, mass_flow, area_m2)
        energy_equation, vapor_equation = moist_air_port_convection(air, area_m2, pressure, temperature, humidity,
            mass_flow, energy_flow, vapor_flow, inner_total_enthalpy, inner_humidity)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, vapor_column), columns,
            (pressure_equation, energy_equation, vapor_equation))
    end
    # 열 포트: T_H = T, 들어오는 열유량 Q.
    heat_port = 3 * chamber_port_count(component) + 1
    heat_column = internals[3 * chamber_port_count(component) + 1]
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += across(point, view, heat_port) - chamber_temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    if !chamber_has_source_port(component)
        return nothing
    end
    # S 포트: T_S = T, x_w,S = x_w. 들어오는 Φ_S, ṁ_w,S가 내부 미지수다.
    stamp_moist_air_source_port!(residual, jacobian, view, point, heat_port + 1,
        internals[3 * chamber_port_count(component) + 2], internals[3 * chamber_port_count(component) + 3],
        chamber_temperature_K, chamber_humidity)
    return nothing
end

# 응결 blend의 폭 비 (Simscape x_ws_factor).
const MOIST_AIR_CONDENSATION_WIDTH = 0.01

"""
    chamber_saturation_humidity(air, p, T, saturation_humidity)

체적실의 포화 비습도 x_ws다 (미량 기체 없음, R_ag = R_a). p_ws_ratio = p/p_ws(T)일 때
p_ws_ratio ≥ RH_ws이면 R_a/(R_a + R_w (p_ws_ratio/RH_ws − 1)), 아니면 1이다.
"""
function chamber_saturation_humidity(air::MoistAirProperties, p, T, saturation_humidity)
    ratio = saturation_pressure_ratio(air, p, T)
    if ratio < saturation_humidity
        return one(ratio)
    end
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    return R_a / (R_a + R_w * (ratio / saturation_humidity - 1))
end

"""
    moist_air_condensation_rate(air, volume_m3, saturation_humidity, time_constant_s, p, T, x_w)

습공기 체적 V의 응결 유량 ṁ_cond = blend(0, x_w − x_ws, 0, 0.01 x_ws, x_w − x_ws) ρ V/τ_cond [kg/s]다.
체적실, 관, 기계 변환기가 함께 쓴다.
"""
function moist_air_condensation_rate(air::MoistAirProperties, volume_m3, saturation_humidity, time_constant_s, p, T,
        x_w)
    saturation = chamber_saturation_humidity(air, p, T, saturation_humidity)
    excess = x_w - saturation
    blended_excess = smooth_blend(0.0, excess, 0.0, MOIST_AIR_CONDENSATION_WIDTH * saturation, excess)
    density = p / (moist_air_gas_constant(air, x_w) * T)
    return blended_excess * density * volume_m3 / time_constant_s
end

"""
    chamber_condensation_rate(component, p, T, x_w)

체적실의 응결 유량 [kg/s] (`moist_air_condensation_rate`, V는 체적실 부피).
"""
chamber_condensation_rate(component::ConstantVolumeChamberMA, p, T, x_w) =
    moist_air_condensation_rate(component.air, component.volume_m3, component.saturation_humidity,
        component.condensation_time_constant_s, p, T, x_w)

"""
    moist_air_volume_rates(air, volume_m3, p, T, x_w, total_mass, total_energy, total_vapor; volume_rate_m3_s=0)

습공기 체적의 (ṗ [Pa/s], Ṫ [K/s], ẋ_w [1/s])를 질량, 에너지, 수증기 식에서 차례로 푼다.
ṁ_tot, Φ_tot, ṁ_w,tot는 응결을 뺀 합이고 dV/dt는 체적 변화율 [m³/s] (기계 변환기)다.
- 질량: (ṗ − Ṫ p/T) V/(R T) − R_a/R ṁ_tot + (R_a − R_w)/R ṁ_w,tot + ρ dV/dt = 0,
- 에너지: Ṫ (c_p/R − 1) p V/T + u_a ṁ_tot + (u_w − u_a) ṁ_w,tot = Φ_tot − p dV/dt,
- 수증기: ẋ_w ρ V + x_w ṁ_tot = ṁ_w,tot.
"""
function moist_air_volume_rates(air::MoistAirProperties, volume_m3, p, T, x_w, total_mass, total_energy, total_vapor;
        volume_rate_m3_s=0.0)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    gas_constant = moist_air_gas_constant(air, x_w)
    density = p / (gas_constant * T)
    specific_heat = moist_air_specific_heat(air, T, x_w)

    # 에너지 식: Ṫ (c_p/R − 1) p V/T = Φ_tot − p dV/dt − u_a ṁ_tot − (u_w − u_a) ṁ_w,tot.
    air_energy = dry_air_enthalpy(air, T) - R_a * T
    vapor_energy = water_vapor_enthalpy(air, T) - R_w * T
    energy_balance = total_energy - p * volume_rate_m3_s - air_energy * total_mass -
        (vapor_energy - air_energy) * total_vapor
    temperature_rate = energy_balance * T / ((specific_heat / gas_constant - 1) * p * volume_m3)
    # 질량 식: (ṗ − Ṫ p/T) V/(R T) = R_a/R ṁ_tot − (R_a − R_w)/R ṁ_w,tot − ρ dV/dt.
    mass_balance = R_a / gas_constant * total_mass - (R_a - R_w) / gas_constant * total_vapor -
        density * volume_rate_m3_s
    pressure_rate = mass_balance * gas_constant * T / volume_m3 + temperature_rate * p / T
    # 수증기 식: ẋ_w ρ V = ṁ_w,tot − x_w ṁ_tot.
    humidity_rate = (total_vapor - x_w * total_mass) / (density * volume_m3)
    return pressure_rate, temperature_rate, humidity_rate
end

"""
    moist_air_chamber_rates(component, p, T, x_w, mass_inflow, energy_inflow, vapor_inflow)

체적실의 (ṗ, Ṫ, ẋ_w)다. ṁ, Φ, ṁ_w는 포트와 열 포트의 합 (응결 전)이고, 응결 ṁ_cond와
응결수 엔탈피 ṁ_cond h_d를 뺀 뒤 `moist_air_volume_rates`로 푼다.
"""
function moist_air_chamber_rates(component::ConstantVolumeChamberMA, p, T, x_w, mass_inflow, energy_inflow,
        vapor_inflow)
    air = component.air
    condensation = chamber_condensation_rate(component, p, T, x_w)
    condensed_enthalpy = condensed_water_enthalpy(air, T)
    return moist_air_volume_rates(air, component.volume_m3, p, T, x_w, mass_inflow - condensation,
        energy_inflow - condensation * condensed_enthalpy, vapor_inflow - condensation)
end

"""
    moist_air_volume_outputs(air, condensation_kg_s, p, T, x_w)

습공기 체적 블록의 출력 10개: (1) W [kg/s], (2~10) F = [p, T, RH, x_w, y_w, HR, 0, 0, 0]
(y_w = x_w R_w/R, RH = y_w p_ws_ratio, HR = (1 − x_ag)/x_ag, x_ag = `dry_air_mass_fraction`(x_w)).
"""
function moist_air_volume_outputs(air::MoistAirProperties, condensation_kg_s, p, T, x_w)
    gas_constant = moist_air_gas_constant(air, x_w)
    mole_fraction = x_w * air.vapor_gas_constant_J_kgK / gas_constant
    dry_fraction = dry_air_mass_fraction(x_w)
    return (condensation_kg_s, p, T, mole_fraction * saturation_pressure_ratio(air, p, T), x_w, mole_fraction,
        (1 - dry_fraction) / dry_fraction, 0.0, 0.0, 0.0)
end

@inline function state_derivatives!(dx, component::ConstantVolumeChamberMA, view, point, mode)
    port_count = chamber_port_count(component)
    mass_inflow = 0.0
    energy_inflow = point.z[view.internals[3 * port_count + 1]]
    vapor_inflow = 0.0
    for k in 1:port_count
        mass_inflow += point.z[view.internals[3 * k - 2]]
        energy_inflow += point.z[view.internals[3 * k - 1]]
        vapor_inflow += point.z[view.internals[3 * k]]
    end
    # 습기 원천: 더한 수증기는 질량과 수증기에 함께 들어간다.
    source_vapor, source_energy = moist_air_source_inflow(component.moisture_source, component.air,
        state(point, view, 2), point, view.internals[end - 1], view.internals[end])
    mass_inflow += source_vapor
    energy_inflow += source_energy
    vapor_inflow += source_vapor
    pressure_rate, temperature_rate, humidity_rate = moist_air_chamber_rates(component, state(point, view, 1),
        state(point, view, 2), state(point, view, 3), mass_inflow, energy_inflow, vapor_inflow)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = humidity_rate
    return nothing
end

@inline function component_outputs!(y, component::ConstantVolumeChamberMA, view, point, mode)
    p = state(point, view, 1)
    T = state(point, view, 2)
    x_w = state(point, view, 3)
    values = moist_air_volume_outputs(component.air, chamber_condensation_rate(component, p, T, x_w), p, T, x_w)
    for k in eachindex(values)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end

# 체적 부품의 출력 2번부터는 상태 (p, T, x_w)의 값이다. 1번 (응결수)만 유량에 달린다.
const MoistAirVolumeComponent = Union{ConstantVolumeChamberMA, PipeMA, MechanicalConverterMA}

state_output_range(component::MoistAirVolumeComponent) = 2:component_outputs(component)

function state_component_outputs!(y, component::MoistAirVolumeComponent, view, point, mode)
    values = moist_air_volume_outputs(component.air, 0.0, state(point, view, 1), state(point, view, 2),
        state(point, view, 3))
    for k in state_output_range(component)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end
