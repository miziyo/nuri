# 습공기의 압력 원천, 유량 원천, 수분 분리기 (작업 059e3a)를 정의한다.
# 세 블록은 포트마다 따로 대류 식을 쓰고 두 포트가 ht_I와 x_w,I를 함께 쓴다 (Simscape `port_convection` 두 개).

"""
    moist_air_isentropic_difference(air, p_1, T_1, p_2, T_2, x_w)

등엔트로피 식 Δs₁₂ = ∫dh/T(T₂) − R ln p₂ − ∫dh/T(T₁) + R ln p₁에 T_atm/c_p,a,atm을 곱한 값 [K]이다.
∫dh/T와 R은 같은 x_w (부품 안의 비습도 x_w,I)로 섞는다 (Simscape `isentropic_relation`).
"""
@inline function moist_air_isentropic_difference(air, p_1, T_1, p_2, T_2, x_w)
    gas_constant = moist_air_gas_constant(air, x_w)
    entropy_2 = moist_air_entropy_integral(air, T_2, x_w) - gas_constant * log(p_2)
    entropy_1 = moist_air_entropy_integral(air, T_1, x_w) - gas_constant * log(p_1)
    return (entropy_2 - entropy_1) * air.atmospheric_temperature_K / moist_air_enthalpy_scale(air)
end

"""
    add_moist_air_source_flows!(residual, jacobian, view, point)

원천의 절점 보존식에 A로 (ṁ, Φ_A, ṁ_w), B로 (−ṁ, Φ_B, −ṁ_w)를 더한다.
내부 미지수 (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ṁ_w를 쓴다.
"""
@inline function add_moist_air_source_flows!(residual, jacobian, view, point)
    columns = view.internals
    mass_flow = internal(point, view, 1)
    vapor_flow = internal(point, view, 4)
    add_flow!(residual, view, 1, mass_flow)
    add_flow!(residual, view, 4, -mass_flow)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[1], -1.0)
    add_flow!(residual, view, 2, internal(point, view, 2))
    add_flow!(residual, view, 5, internal(point, view, 3))
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 5), columns[3], 1.0)
    add_flow!(residual, view, 3, vapor_flow)
    add_flow!(residual, view, 6, -vapor_flow)
    add_jacobian!(jacobian, port_node(view, 3), columns[4], 1.0)
    add_jacobian!(jacobian, port_node(view, 6), columns[4], -1.0)
    return nothing
end

"""
    moist_air_source_layout(isentropic, outlet_temperatures)

원천의 내부 미지수 개수다. (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ṁ_w, (5) ht_I, (6) x_w,I,
나가는 온도가 필요하면 (7) T_out,A, (8) T_out,B, 등엔트로피이면 (9) T_in,A, (10) T_in,B다.
"""
function moist_air_source_layout(isentropic, outlet_temperatures)
    if isentropic
        return 10
    end
    if outlet_temperatures
        return 8
    end
    return 6
end

# 원천 내부 미지수의 시작값: 유량 0, ht_I = h(T_atm, 0.005), x_w,I = 0.005, 온도 T_atm.
function moist_air_source_start(air::MoistAirProperties, internal_count)
    humidity = nominal_across(MoistAirWater)
    enthalpy = moist_air_enthalpy(air, air.atmospheric_temperature_K, humidity)
    values = [0.0, 0.0, 0.0, 0.0, enthalpy, humidity]
    for _ in 7:internal_count
        push!(values, air.atmospheric_temperature_K)
    end
    return values
end

# 원천의 Newton 보정량 한도: 포트 온도·비습도, ht_I, x_w,I, 내부 온도.
@inline function limit_moist_air_source_step!(step, air, view, internal_count)
    clip_moist_air_port_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(air))
    clip_newton_step!(step, view.internals[6], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    for k in 7:internal_count
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    moist_air_source_equations(component, variables, source_equation)

원천의 식을 반환한다. variables는 (p_A, T_A, x_A, p_B, T_B, x_B, 내부 미지수…) 순서의 이중수다.
- 식 1: source_equation(variables) (압력 차 또는 유량),
- 식 2: Φ_A + Φ_B + P = 0,
- 식 3~6: A 대류 (ṁ, Φ_A, ṁ_w)와 B 대류 (−ṁ, Φ_B, −ṁ_w), 면적은 S_A와 S_B,
- 식 7, 8 (나가는 온도가 있을 때): h(T_out,A) + (R T_out,A/p_A)|…|(ṁ/S_A)²/2 = ht_I, B도 같다 (c_p,a,atm으로 나눔),
- 식 9, 10 (등엔트로피): Δs(p_A, T_in,A → p_B, T_out,B) = 0, Δs(p_B, T_in,B → p_A, T_out,A) = 0.
등엔트로피 일률 P = ṁ (ht_I − ht_in,A) (ṁ ≥ 0), −ṁ (ht_I − ht_in,B) (ṁ < 0)이고
ht_in,A = h(T_in,A) + (R T_in,A/p_A)|…|(ṁ/S_A)²/2다. `:none`이면 P = 0이다. h, R, ∫dh/T는 x_w,I로 섞는다.
"""
@inline function moist_air_source_equations(component, variables, source_equation)
    air = component.air
    area_a = component.area_a_m2
    area_b = component.area_b_m2
    pressure_a = variables[1]
    pressure_b = variables[4]
    mass_flow = variables[7]
    energy_flow_a = variables[8]
    energy_flow_b = variables[9]
    vapor_flow = variables[10]
    inner_total_enthalpy = variables[11]
    inner_humidity = variables[12]

    # 두 포트의 대류.
    energy_a, vapor_a = moist_air_port_convection(air, area_a, pressure_a, variables[2], variables[3], mass_flow,
        energy_flow_a, vapor_flow, inner_total_enthalpy, inner_humidity)
    energy_b, vapor_b = moist_air_port_convection(air, area_b, pressure_b, variables[5], variables[6], -mass_flow,
        energy_flow_b, -vapor_flow, inner_total_enthalpy, inner_humidity)
    common = (energy_a, vapor_a, energy_b, vapor_b)

    if !component.isentropic
        balance_equation = energy_flow_a + energy_flow_b
        if !component.outlet_temperatures
            return (source_equation(variables), balance_equation, common...)
        end
    end

    # 나가는 온도의 전엔탈피 식.
    scale = moist_air_enthalpy_scale(air)
    outlet_temperature_a = variables[13]
    outlet_temperature_b = variables[14]
    outlet_equation_a = (moist_air_inner_total_enthalpy(air, pressure_a, outlet_temperature_a, inner_humidity,
        mass_flow, area_a) - inner_total_enthalpy) / scale
    outlet_equation_b = (moist_air_inner_total_enthalpy(air, pressure_b, outlet_temperature_b, inner_humidity,
        mass_flow, area_b) - inner_total_enthalpy) / scale
    if !component.isentropic
        return (source_equation(variables), balance_equation, common..., outlet_equation_a, outlet_equation_b)
    end

    # 등엔트로피 식과 일률.
    inlet_temperature_a = variables[15]
    inlet_temperature_b = variables[16]
    entropy_a = moist_air_isentropic_difference(air, pressure_a, inlet_temperature_a, pressure_b,
        outlet_temperature_b, inner_humidity)
    entropy_b = moist_air_isentropic_difference(air, pressure_b, inlet_temperature_b, pressure_a,
        outlet_temperature_a, inner_humidity)
    if mass_flow >= 0
        inlet_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_a, inlet_temperature_a, inner_humidity,
            mass_flow, area_a)
        power = mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    else
        inlet_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_b, inlet_temperature_b, inner_humidity,
            mass_flow, area_b)
        power = -mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    end
    balance_equation = energy_flow_a + energy_flow_b + power
    return (source_equation(variables), balance_equation, common..., outlet_equation_a, outlet_equation_b,
        entropy_a, entropy_b)
end

# 원천의 공통 조립: 내부 미지수 개수 I에 맞추어 이중수를 만든다.
@inline function evaluate_moist_air_source!(residual, jacobian, component, view, point, source_equation)
    add_moist_air_source_flows!(residual, jacobian, view, point)
    internal_count = component_internals(component)
    if internal_count == 10
        columns = gas_local_columns(view, Val(6), Val(10))
        variables = seed_duals(gas_local_values(point, view, Val(6), Val(10)))
    elseif internal_count == 8
        columns = gas_local_columns(view, Val(6), Val(8))
        variables = seed_duals(gas_local_values(point, view, Val(6), Val(8)))
    else
        columns = gas_local_columns(view, Val(6), Val(6))
        variables = seed_duals(gas_local_values(point, view, Val(6), Val(6)))
    end
    equations = moist_air_source_equations(component, variables, source_equation)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

"""
    PressureSourceMA(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)

포트 사이 압력 차 p_B − p_A = Δp를 정한다. `:constant`는 pressure_differential_Pa, `:controlled`는 입력 u [Pa]다.
A로 들어가는 ṁ, ṁ_w는 B에서 나가고 에너지 균형은 Φ_A + Φ_B + P = 0이다 (식은 `moist_air_source_equations`).
내부 미지수: ṁ, Φ_A, Φ_B, ṁ_w, ht_I, x_w,I, 등엔트로피이면 T_out,A, T_out,B, T_in,A, T_in,B.
검사: 면적 > 0.
"""
struct PressureSourceMA <: Component
    controlled::Bool
    pressure_differential_Pa::Float64
    isentropic::Bool
    outlet_temperatures::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
end

function PressureSourceMA(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    pressure_differential_Pa = liquid_parameter(pressure_differential_Pa, :pressure_differential_Pa)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    isentropic = power_spec === :isentropic
    return PressureSourceMA(source_type === :controlled, pressure_differential_Pa, isentropic, isentropic,
        area_A_m2, area_B_m2, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::PressureSourceMA, port_parameters)
    return PressureSourceMA(component.controlled, component.pressure_differential_Pa, component.isentropic,
        component.outlet_temperatures, component.area_a_m2, component.area_b_m2, port_parameters[1])
end

port_domains(::PressureSourceMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::PressureSourceMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(component::PressureSourceMA) =
    moist_air_source_layout(component.isentropic, component.outlet_temperatures)
component_inputs(component::PressureSourceMA) = component.controlled ? 1 : 0
is_linear(::PressureSourceMA) = false
initial_internals(component::PressureSourceMA) = moist_air_source_start(component.air, component_internals(component))
limit_newton_step!(component::PressureSourceMA, view, p, step) =
    limit_moist_air_source_step!(step, component.air, view, component_internals(component))

@inline function evaluate!(residual, jacobian, component::PressureSourceMA, view, point, mode)
    if component.controlled
        differential_Pa = input(point, view, 1)
    else
        differential_Pa = component.pressure_differential_Pa
    end
    # 식 1: p_B − p_A − Δp = 0.
    source_equation(variables) = variables[4] - variables[1] - differential_Pa
    evaluate_moist_air_source!(residual, jacobian, component, view, point, source_equation)
    return nothing
end

"""
    FlowRateSourceMA(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        volumetric_flow_conditions=:standard, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        standard_relative_humidity=0.65, power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)

포트 A에서 부품으로 들어가 B로 나가는 질량 유량 ṁ을 정한다. `:mass`는 ṁ = 지정값 [kg/s]다.
`:volumetric`은 부피 유량 V [m³/s]로 ṁ = V ρ다. 표준 조건 (`:standard`)은 ρ = `standard_moist_air_density`(p_std,
T_std, RH_std), 실제 조건 (`:actual`)은 V ≥ 0이면 p_B/(R T_out,B), V < 0이면 p_A/(R T_out,A)다 (R = R(x_w,I)).
`:constant`는 매개변수, `:controlled`는 입력 u를 쓴다. 에너지 균형과 일률은 `PressureSourceMA`와 같다.
실제 조건 부피 유량은 `:none`에서도 나가는 온도 T_out,A, T_out,B를 내부 미지수로 둔다.
검사: 면적, 표준 압력과 온도 > 0, 0 ≤ RH_std ≤ 1.
"""
struct FlowRateSourceMA <: Component
    controlled::Bool
    volumetric::Bool
    actual_conditions::Bool
    flow_value::Float64
    standard_pressure_Pa::Float64
    standard_temperature_K::Float64
    standard_relative_humidity::Float64
    standard_density_kg_m3::Float64
    isentropic::Bool
    outlet_temperatures::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
end

function FlowRateSourceMA(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        volumetric_flow_conditions=:standard, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        standard_relative_humidity=0.65, power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    flow_type = liquid_choice(flow_type, :flow_type, (:mass, :volumetric))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    volumetric_flow_m3_s = liquid_parameter(volumetric_flow_m3_s, :volumetric_flow_m3_s)
    volumetric_flow_conditions = liquid_choice(volumetric_flow_conditions, :volumetric_flow_conditions,
        (:standard, :actual))
    standard_pressure_Pa = positive_liquid_parameter(standard_pressure_Pa, :standard_pressure_Pa)
    standard_temperature_K = positive_liquid_parameter(standard_temperature_K, :standard_temperature_K)
    standard_relative_humidity = liquid_parameter(standard_relative_humidity, :standard_relative_humidity)
    if standard_relative_humidity < 0 || standard_relative_humidity > 1
        throw(ArgumentError("standard_relative_humidity must be between 0 and 1"))
    end
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    volumetric = flow_type === :volumetric
    actual_conditions = volumetric && volumetric_flow_conditions === :actual
    isentropic = power_spec === :isentropic
    flow_value = volumetric ? volumetric_flow_m3_s : mass_flow_kg_s
    return FlowRateSourceMA(source_type === :controlled, volumetric, actual_conditions, flow_value,
        standard_pressure_Pa, standard_temperature_K, standard_relative_humidity, 0.0, isentropic,
        isentropic || actual_conditions, area_A_m2, area_B_m2, DEFAULT_MOIST_AIR)
end

# 표준 밀도는 연결 묶음의 물성으로 다시 계산한다.
function with_domain_parameters(component::FlowRateSourceMA, port_parameters)
    air = port_parameters[1]
    standard_density = standard_moist_air_density(air, component.standard_pressure_Pa,
        component.standard_temperature_K, component.standard_relative_humidity)
    return FlowRateSourceMA(component.controlled, component.volumetric, component.actual_conditions,
        component.flow_value, component.standard_pressure_Pa, component.standard_temperature_K,
        component.standard_relative_humidity, standard_density, component.isentropic,
        component.outlet_temperatures, component.area_a_m2, component.area_b_m2, air)
end

port_domains(::FlowRateSourceMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::FlowRateSourceMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(component::FlowRateSourceMA) =
    moist_air_source_layout(component.isentropic, component.outlet_temperatures)
component_inputs(component::FlowRateSourceMA) = component.controlled ? 1 : 0
is_linear(::FlowRateSourceMA) = false
initial_internals(component::FlowRateSourceMA) = moist_air_source_start(component.air, component_internals(component))
limit_newton_step!(component::FlowRateSourceMA, view, p, step) =
    limit_moist_air_source_step!(step, component.air, view, component_internals(component))

@inline function evaluate!(residual, jacobian, component::FlowRateSourceMA, view, point, mode)
    air = component.air
    if component.controlled
        flow_value = input(point, view, 1)
    else
        flow_value = component.flow_value
    end
    # 식 1: ṁ − 지정 유량 = 0 (부피 유량은 ṁ − V ρ = 0).
    function source_equation(variables)
        mass_flow = variables[7]
        if !component.volumetric
            return mass_flow - flow_value
        end
        if !component.actual_conditions
            return mass_flow - flow_value * component.standard_density_kg_m3
        end
        gas_constant = moist_air_gas_constant(air, variables[12])
        if flow_value >= 0
            outlet_density = variables[4] / (gas_constant * variables[14])
        else
            outlet_density = variables[1] / (gas_constant * variables[13])
        end
        return mass_flow - flow_value * outlet_density
    end
    evaluate_moist_air_source!(residual, jacobian, component, view, point, source_equation)
    return nothing
end

"""
    MoistureSeparatorMA(; fraction_vapor_removed=0.5, vapor_condensed=false, fraction_droplets_removed=0.5,
        nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0, area_m2=0.01,
        laminar_fraction=1e-3)

흐름에서 수증기 일부를 빼는 2포트 부품이다 (Simscape Moisture Separator (MA)). 질량은 보존되지 않는다.
ṁ_A, ṁ_B는 각 포트로 들어가는 유량, ṁ_avg = (ṁ_A − ṁ_B)/2, ṁ_lam = (층류 비) ṁ_nom, f = 수증기 제거 비일 때
- 압력: ρ_nom = 0이면 p_A − p_B = K₂ ṁ_A √(ṁ_A² + ṁ_lam²) (K₂ = Δp_nom/ṁ_nom²),
  ρ_nom > 0이면 p_A − p_B = K₁ ṁ_A √((ṁ_A v_in)² + (ṁ_lam v̄)²) (K₁ = Δp_nom ρ_nom/ṁ_nom², v = R T/p는 절점 값),
- 제거: ṁ_avg > 0이면 ṁ_w,rem = f ṁ_A tanh(3 ṁ_avg/ṁ_lam) x_A, Φ_rem = ṁ_w,rem h_A,
  ṁ_avg < 0이면 ṁ_w,rem = −f ṁ_B tanh(3 ṁ_avg/ṁ_lam) x_B, Φ_rem = ṁ_w,rem h_B, 0이면 0이다.
  x와 h는 절점 값이고 h는 응결이면 h_d(T) = h_w − h_w_vap, 아니면 h_w(T)다,
- 균형: ṁ_A + ṁ_B = ṁ_w,rem, ṁ_w,A + ṁ_w,B = ṁ_w,rem, Φ_A + Φ_B = Φ_rem,
- 두 포트 대류 (면적 S, ht_I와 x_w,I 공유).
압력 식은 역함수 꼴 ṁ_A = g(p_A − p_B)로 풀고 v_in은 압력 차의 부호로 고른다.
출력: (1) W = ṁ_w,rem [kg/s], (2) D = 0 (물방울 없음).
내부 미지수: (1) ṁ_A, (2) ṁ_B, (3) Φ_A, (4) Φ_B, (5) ṁ_w,A, (6) ṁ_w,B, (7) ht_I, (8) x_w,I.
검사: Δp_nom, ṁ_nom, 면적, 층류 비 > 0, ρ_nom ≥ 0, 0 ≤ 제거 비 ≤ 1.
"""
struct MoistureSeparatorMA <: Component
    fraction_vapor_removed::Float64
    vapor_condensed::Bool
    nominal_pressure_drop_Pa::Float64
    nominal_mass_flow_kg_s::Float64
    nominal_density_kg_m3::Float64
    laminar_mass_flow_kg_s::Float64
    area_m2::Float64
    air::MoistAirProperties
end

function moist_air_fraction_parameter(value, name)
    value = liquid_parameter(value, name)
    if value < 0 || value > 1
        throw(ArgumentError("$name must be between 0 and 1"))
    end
    return value
end

function MoistureSeparatorMA(; fraction_vapor_removed=0.5, vapor_condensed=false, fraction_droplets_removed=0.5,
        nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0, area_m2=0.01,
        laminar_fraction=1e-3)
    fraction_vapor_removed = moist_air_fraction_parameter(fraction_vapor_removed, :fraction_vapor_removed)
    vapor_condensed = liquid_flag(vapor_condensed, :vapor_condensed)
    moist_air_fraction_parameter(fraction_droplets_removed, :fraction_droplets_removed)
    nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
    nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    nominal_density_kg_m3 = liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    if nominal_density_kg_m3 < 0
        throw(ArgumentError("nominal_density_kg_m3 must be zero or positive"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
    return MoistureSeparatorMA(fraction_vapor_removed, vapor_condensed, nominal_pressure_drop_Pa,
        nominal_mass_flow_kg_s, nominal_density_kg_m3, laminar_fraction * nominal_mass_flow_kg_s, area_m2,
        DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::MoistureSeparatorMA, port_parameters)
    return MoistureSeparatorMA(component.fraction_vapor_removed, component.vapor_condensed,
        component.nominal_pressure_drop_Pa, component.nominal_mass_flow_kg_s, component.nominal_density_kg_m3,
        component.laminar_mass_flow_kg_s, component.area_m2, port_parameters[1])
end

port_domains(::MoistureSeparatorMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::MoistureSeparatorMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(::MoistureSeparatorMA) = 8
component_outputs(::MoistureSeparatorMA) = 2
is_linear(::MoistureSeparatorMA) = false

function initial_internals(component::MoistureSeparatorMA)
    humidity = nominal_across(MoistAirWater)
    enthalpy = moist_air_enthalpy(component.air, component.air.atmospheric_temperature_K, humidity)
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, enthalpy, humidity]
end

function limit_newton_step!(component::MoistureSeparatorMA, view, p, step)
    clip_moist_air_port_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(component.air))
    clip_newton_step!(step, view.internals[8], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    return nothing
end

"""
    moisture_separator_removal(component, variables)

제거되는 수증기 유량 ṁ_w,rem [kg/s]와 에너지 유량 Φ_rem [W]을 반환한다 (식은 `MoistureSeparatorMA`).
variables는 (p_A, T_A, x_A, p_B, T_B, x_B, ṁ_A, ṁ_B, …) 순서다.
"""
@inline function moisture_separator_removal(component::MoistureSeparatorMA, variables)
    air = component.air
    flow_a = variables[7]
    flow_b = variables[8]
    average_flow = (flow_a - flow_b) / 2
    transition = tanh(3 * average_flow / component.laminar_mass_flow_kg_s)
    if average_flow > 0
        removed_vapor = component.fraction_vapor_removed * flow_a * transition * variables[3]
        temperature = variables[2]
    elseif average_flow < 0
        removed_vapor = -component.fraction_vapor_removed * flow_b * transition * variables[6]
        temperature = variables[5]
    else
        zero_flow = zero(average_flow)
        return zero_flow, zero_flow
    end
    if component.vapor_condensed
        removed_enthalpy = condensed_water_enthalpy(air, temperature)
    else
        removed_enthalpy = water_vapor_enthalpy(air, temperature)
    end
    return removed_vapor, removed_vapor * removed_enthalpy
end

@inline function evaluate!(residual, jacobian, component::MoistureSeparatorMA, view, point, mode)
    air = component.air
    internals = view.internals
    # 포트 유량: A로 (ṁ_A, Φ_A, ṁ_w,A), B로 (ṁ_B, Φ_B, ṁ_w,B).
    for k in 1:3
        flow_a_column = internals[2 * k - 1]
        flow_b_column = internals[2 * k]
        add_flow!(residual, view, k, point.z[flow_a_column])
        add_flow!(residual, view, k + 3, point.z[flow_b_column])
        add_jacobian!(jacobian, port_node(view, k), flow_a_column, 1.0)
        add_jacobian!(jacobian, port_node(view, k + 3), flow_b_column, 1.0)
    end
    columns = gas_local_columns(view, Val(6), Val(8))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(8)))
    pressure_a = variables[1]
    pressure_b = variables[4]
    flow_a = variables[7]
    flow_b = variables[8]
    energy_a = variables[9]
    energy_b = variables[10]
    vapor_a = variables[11]
    vapor_b = variables[12]
    inner_total_enthalpy = variables[13]
    inner_humidity = variables[14]
    pressure_drop = pressure_a - pressure_b
    nominal_flow_squared = component.nominal_mass_flow_kg_s^2

    # 식 1: 압력 법칙의 역함수 꼴 ṁ_A − g(p_A − p_B) = 0.
    if component.nominal_density_kg_m3 > 0
        volume_a = moist_air_gas_constant(air, variables[3]) * variables[2] / pressure_a
        volume_b = moist_air_gas_constant(air, variables[6]) * variables[5] / pressure_b
        average_volume = (volume_a + volume_b) / 2
        inflow_volume = pressure_drop >= 0 ? volume_a : volume_b
        coefficient = component.nominal_pressure_drop_Pa * component.nominal_density_kg_m3 / nominal_flow_squared *
            inflow_volume
        scale = component.laminar_mass_flow_kg_s * average_volume / inflow_volume
        flow_equation = flow_a - inverse_quadratic_value(pressure_drop, coefficient, scale)
    else
        coefficient = component.nominal_pressure_drop_Pa / nominal_flow_squared
        flow_equation = flow_a - inverse_quadratic_value(pressure_drop, coefficient,
            component.laminar_mass_flow_kg_s)
    end

    # 식 2~4: 질량, 수증기, 에너지 균형.
    removed_vapor, removed_energy = moisture_separator_removal(component, variables)
    mass_equation = flow_a + flow_b - removed_vapor
    vapor_equation = vapor_a + vapor_b - removed_vapor
    energy_equation = energy_a + energy_b - removed_energy

    # 식 5~8: 두 포트의 대류.
    convection_energy_a, convection_vapor_a = moist_air_port_convection(air, component.area_m2, pressure_a,
        variables[2], variables[3], flow_a, energy_a, vapor_a, inner_total_enthalpy, inner_humidity)
    convection_energy_b, convection_vapor_b = moist_air_port_convection(air, component.area_m2, pressure_b,
        variables[5], variables[6], flow_b, energy_b, vapor_b, inner_total_enthalpy, inner_humidity)
    stamp_dual_rows!(residual, jacobian, internals, columns,
        (flow_equation, mass_equation, vapor_equation, energy_equation, convection_energy_a, convection_vapor_a,
            convection_energy_b, convection_vapor_b))
    return nothing
end

@inline function component_outputs!(y, component::MoistureSeparatorMA, view, point, mode)
    values = gas_local_values(point, view, Val(6), Val(8))
    removed_vapor, _ = moisture_separator_removal(component, values)
    y[view.outputs[1]] = removed_vapor
    y[view.outputs[2]] = 0.0
    return nothing
end
