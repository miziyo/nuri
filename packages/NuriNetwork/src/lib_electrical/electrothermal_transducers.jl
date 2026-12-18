# 전기-열 변환기 (Thermistor, PTC Thermistor, Thermocouple, Peltier Device)와 Strain Gauge를 조립한다.

# 열 포트 (포트 번호 port)의 온도를 상태 T에 묶고, 그 포트로 들어가는 열유량을 내부 미지수 k로 구한다.
@inline function ee_stamp_thermal_body!(residual, jacobian, view, point, port, k)
    heat_flow_W = internal(point, view, k)
    heat_flow_index = view.internals[k]
    thermal_node = port_node(view, port)
    add_flow!(residual, view, port, heat_flow_W)
    add_jacobian!(jacobian, thermal_node, heat_flow_index, 1.0)
    add_equation!(residual, view, k, across(point, view, port) - state(point, view, 1))
    add_jacobian!(jacobian, heat_flow_index, thermal_node, 1.0)
    return nothing
end

@inline function ee_heat_capacity_J_K(time_constant_s, dissipation_factor_W_K)
    time_constant_s = positive_electrical_parameter(time_constant_s, :time_constant_s)
    dissipation_factor_W_K = positive_electrical_parameter(dissipation_factor_W_K, :dissipation_factor_W_K)
    return time_constant_s * dissipation_factor_W_K
end

"""
    ThermalResistiveSensor(; law=:ntc, nominal_resistance_Ohm=1000, reference_temperature_K=298.15,
                           B_K=3500, alpha0_1_K=-0.01, R1_Ohm=10000, alpha1_1_K=1, T1_K=398.15,
                           A_1_degC=3.9083e-3, B_1_degC2=-5.775e-7, C_1_degC4=-4.183e-12,
                           time_constant_s=5, dissipation_factor_W_K=0.75e-3, initial_temperature_K=298.15)

포트 (+, −, A)이고 저항 R(T)가 몸체 온도 T [K]를 따른다. 내부 미지수는 + 포트로 들어가는 전류 i와 A 포트로
들어가는 열유량 Q다. 열 식은 Q = K_d t_c dT/dt − i² R이다 (열 용량 K_d t_c).

- `:ntc` (Thermistor): R = R₀ exp(B (1/T − 1/T₀)).
- `:ptc_switching` (PTC Thermistor, Switching Thermistor): T ≤ T_c이면 R = R₀ exp(α₀ (T − T₀)), 아니면
  R = R₁ exp(α₁ (T − T₁)). T_c = (ln R₁ − ln R₀ + α₀ T₀ − α₁ T₁)/(α₀ − α₁)라 R은 T_c에서 이어진다.
- `:rtd` (PTC Thermistor, Callendar–Van Dusen): t = T − 273.15 [°C], R = R₀ (1 + A t + B t² + C (t − 100) t³)
  (t ≤ 0), R = R₀ (1 + A t + B t²) (t ≥ 0). R₀은 0 °C의 저항이다.
"""
struct ThermalResistiveSensor <: Component
    law::Symbol
    nominal_resistance_Ohm::Float64
    reference_temperature_K::Float64
    B_K::Float64
    alpha0_1_K::Float64
    R1_Ohm::Float64
    alpha1_1_K::Float64
    T1_K::Float64
    curie_temperature_K::Float64
    A_1_degC::Float64
    B_1_degC2::Float64
    C_1_degC4::Float64
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64

    function ThermalResistiveSensor(; law=:ntc, nominal_resistance_Ohm=1000, reference_temperature_K=298.15,
                                    B_K=3500, alpha0_1_K=-0.01, R1_Ohm=10000, alpha1_1_K=1, T1_K=398.15,
                                    A_1_degC=3.9083e-3, B_1_degC2=-5.775e-7, C_1_degC4=-4.183e-12,
                                    time_constant_s=5, dissipation_factor_W_K=0.75e-3, initial_temperature_K=298.15)
        if law ∉ (:ntc, :ptc_switching, :rtd)
            throw(ArgumentError("law must be :ntc, :ptc_switching or :rtd"))
        end
        nominal_resistance_Ohm = positive_electrical_parameter(nominal_resistance_Ohm, :nominal_resistance_Ohm)
        reference_temperature_K = positive_electrical_parameter(reference_temperature_K, :reference_temperature_K)
        B_K = finite_electrical_parameter(B_K, :B_K)
        alpha0_1_K = finite_electrical_parameter(alpha0_1_K, :alpha0_1_K)
        R1_Ohm = positive_electrical_parameter(R1_Ohm, :R1_Ohm)
        alpha1_1_K = finite_electrical_parameter(alpha1_1_K, :alpha1_1_K)
        T1_K = positive_electrical_parameter(T1_K, :T1_K)
        A_1_degC = finite_electrical_parameter(A_1_degC, :A_1_degC)
        B_1_degC2 = finite_electrical_parameter(B_1_degC2, :B_1_degC2)
        C_1_degC4 = finite_electrical_parameter(C_1_degC4, :C_1_degC4)
        initial_temperature_K = positive_electrical_parameter(initial_temperature_K, :initial_temperature_K)
        curie_temperature_K = NaN
        if law === :ptc_switching
            if alpha0_1_K >= 0
                throw(ArgumentError("alpha0_1_K must be negative"))
            end
            if alpha1_1_K <= 0
                throw(ArgumentError("alpha1_1_K must be positive"))
            end
            curie_temperature_K = (log(R1_Ohm) - log(nominal_resistance_Ohm) + alpha0_1_K * reference_temperature_K -
                alpha1_1_K * T1_K) / (alpha0_1_K - alpha1_1_K)
        end
        heat_capacity_J_K = ee_heat_capacity_J_K(time_constant_s, dissipation_factor_W_K)
        return new(law, nominal_resistance_Ohm, reference_temperature_K, B_K, alpha0_1_K, R1_Ohm, alpha1_1_K, T1_K,
            curie_temperature_K, A_1_degC, B_1_degC2, C_1_degC4, heat_capacity_J_K, initial_temperature_K)
    end
end

"""
    Thermistor(; nominal_resistance_Ohm=1000, B_K=3500, reference_temperature_K=298.15, time_constant_s=5,
               dissipation_factor_W_K=0.75e-3, initial_temperature_K=298.15)

Thermistor (NTC, B 매개변수 식). `ThermalResistiveSensor`의 `:ntc`다.
"""
function Thermistor(; nominal_resistance_Ohm=1000, B_K=3500, reference_temperature_K=298.15, time_constant_s=5,
                    dissipation_factor_W_K=0.75e-3, initial_temperature_K=298.15)
    return ThermalResistiveSensor(; law=:ntc, nominal_resistance_Ohm, B_K, reference_temperature_K, time_constant_s,
        dissipation_factor_W_K, initial_temperature_K)
end

"""
    PTCThermistor(; parameterization=:switching, nominal_resistance_Ohm=nothing, alpha0_1_K=-0.01,
                  reference_temperature_K=298.15, R1_Ohm=10000, alpha1_1_K=1, T1_K=398.15, A_1_degC=3.9083e-3,
                  B_1_degC2=-5.775e-7, C_1_degC4=-4.183e-12, time_constant_s=5, dissipation_factor_W_K=0.75e-3,
                  initial_temperature_K=298.15)

PTC Thermistor. `:switching`이면 R₀ 기본값 1000 Ω (T₀에서), `:rtd`이면 100 Ω (0 °C에서)이다.
"""
function PTCThermistor(; parameterization=:switching, nominal_resistance_Ohm=nothing, alpha0_1_K=-0.01,
                       reference_temperature_K=298.15, R1_Ohm=10000, alpha1_1_K=1, T1_K=398.15, A_1_degC=3.9083e-3,
                       B_1_degC2=-5.775e-7, C_1_degC4=-4.183e-12, time_constant_s=5, dissipation_factor_W_K=0.75e-3,
                       initial_temperature_K=298.15)
    if parameterization ∉ (:switching, :rtd)
        throw(ArgumentError("parameterization must be :switching or :rtd"))
    end
    law = parameterization === :switching ? :ptc_switching : :rtd
    if nominal_resistance_Ohm === nothing
        nominal_resistance_Ohm = parameterization === :switching ? 1000 : 100
    end
    return ThermalResistiveSensor(; law, nominal_resistance_Ohm, alpha0_1_K, reference_temperature_K, R1_Ohm,
        alpha1_1_K, T1_K, A_1_degC, B_1_degC2, C_1_degC4, time_constant_s, dissipation_factor_W_K,
        initial_temperature_K)
end

"""
    sensor_resistance_Ohm(component::ThermalResistiveSensor, temperature_K)

몸체 온도 T [K]에서의 저항 R [Ω]이다.
"""
function sensor_resistance_Ohm(component::ThermalResistiveSensor, temperature_K)
    if component.law === :ntc
        return component.nominal_resistance_Ohm *
            exp(component.B_K * (1 / temperature_K - 1 / component.reference_temperature_K))
    elseif component.law === :ptc_switching
        if temperature_K <= component.curie_temperature_K
            return component.nominal_resistance_Ohm *
                exp(component.alpha0_1_K * (temperature_K - component.reference_temperature_K))
        end
        return component.R1_Ohm * exp(component.alpha1_1_K * (temperature_K - component.T1_K))
    end
    celsius = temperature_K - 273.15
    factor = 1 + component.A_1_degC * celsius + component.B_1_degC2 * celsius^2
    if celsius <= 0
        factor += component.C_1_degC4 * (celsius - 100) * celsius^3
    end
    return component.nominal_resistance_Ohm * factor
end

port_domains(::ThermalResistiveSensor) = (Electrical, Electrical, Thermal)
component_states(::ThermalResistiveSensor) = 1
component_internals(::ThermalResistiveSensor) = 2
momentum_states(::ThermalResistiveSensor) = (1,)
is_linear(::ThermalResistiveSensor) = false
initial_states(component::ThermalResistiveSensor) = [component.initial_temperature_K]

@inline function evaluate!(residual, jacobian, component::ThermalResistiveSensor, view, point, mode)
    resistance_Ohm = sensor_resistance_Ohm(component, state(point, view, 1))
    stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)
    return ee_stamp_thermal_body!(residual, jacobian, view, point, 3, 2)
end

@inline function state_derivatives!(dx, component::ThermalResistiveSensor, view, point, mode)
    resistance_Ohm = sensor_resistance_Ohm(component, state(point, view, 1))
    joule_heating_W = resistance_Ohm * internal(point, view, 1)^2
    dx[view.states[1]] = (internal(point, view, 2) + joule_heating_W) / component.heat_capacity_J_K
    return nothing
end

"""
    Thermocouple(; coefficients_mV=zeros(9), exponential_mV=nothing, reference_temperature_K=273.15,
                 time_constant_s=1, dissipation_factor_W_K=1e-3, initial_temperature_K=298.15)

포트 (+, −, A)이다. t = T − T_ref [°C 차]일 때 e₊ − e₋ = E(t)/1000 [V]이고
E = c₀ + c₁ t + … + cₙ tⁿ [mV]다. `exponential_mV = (a₀, a₁, a₂)`이면 (Type K, t ≥ 0 °C) a₀ exp(a₁ (t − a₂)²)를
더한다. 열 식은 Q = K_d t_c dT/dt다 (문서 식의 i² R 항은 저항이 정의되지 않아 0으로 둔다).
내부 미지수는 + 포트로 들어가는 전류 i와 A 포트로 들어가는 열유량 Q다.
"""
struct Thermocouple <: Component
    coefficients_mV::Vector{Float64}
    exponential_mV::NTuple{3, Float64}
    reference_temperature_K::Float64
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64

    function Thermocouple(; coefficients_mV=zeros(9), exponential_mV=nothing, reference_temperature_K=273.15,
                          time_constant_s=1, dissipation_factor_W_K=1e-3, initial_temperature_K=298.15)
        coefficients_mV = Float64[finite_electrical_parameter(c, :coefficients_mV) for c in coefficients_mV]
        if isempty(coefficients_mV) || length(coefficients_mV) > 15
            throw(ArgumentError("coefficients_mV must have 1 to 15 elements"))
        end
        if exponential_mV === nothing
            exponential_mV = (0.0, 0.0, 0.0)
        end
        if length(exponential_mV) != 3
            throw(ArgumentError("exponential_mV must have 3 elements"))
        end
        exponential = Tuple(Float64(finite_electrical_parameter(a, :exponential_mV)) for a in exponential_mV)
        reference_temperature_K = positive_electrical_parameter(reference_temperature_K, :reference_temperature_K)
        initial_temperature_K = positive_electrical_parameter(initial_temperature_K, :initial_temperature_K)
        heat_capacity_J_K = ee_heat_capacity_J_K(time_constant_s, dissipation_factor_W_K)
        return new(coefficients_mV, exponential, reference_temperature_K, heat_capacity_J_K, initial_temperature_K)
    end
end

"""
    thermocouple_voltage_V(component::Thermocouple, temperature_K)

몸체 온도 T [K]에서의 열기전력 [V]이다.
"""
function thermocouple_voltage_V(component::Thermocouple, temperature_K)
    difference = temperature_K - component.reference_temperature_K
    value_mV = evalpoly(difference, component.coefficients_mV)
    a0, a1, a2 = component.exponential_mV
    value_mV += a0 * exp(a1 * (difference - a2)^2)
    return value_mV / 1000
end

port_domains(::Thermocouple) = (Electrical, Electrical, Thermal)
component_states(::Thermocouple) = 1
component_internals(::Thermocouple) = 2
momentum_states(::Thermocouple) = (1,)
is_linear(::Thermocouple) = false
initial_states(component::Thermocouple) = [component.initial_temperature_K]

@inline function evaluate!(residual, jacobian, component::Thermocouple, view, point, mode)
    evaluate_across_source!(residual, jacobian, view, point, thermocouple_voltage_V(component, state(point, view, 1)))
    return ee_stamp_thermal_body!(residual, jacobian, view, point, 3, 2)
end

@inline function state_derivatives!(dx, component::Thermocouple, view, point, mode)
    dx[view.states[1]] = internal(point, view, 2) / component.heat_capacity_J_K
    return nothing
end

"""
    PeltierDevice(; seebeck_V_K=220e-6, resistance_Ohm=0.02, thermal_conductance_W_K=1.5e-3)

포트 (+, −, A, B)이다. 전류 i는 +에서 −로 흐르고 내부 미지수다.
v = α (T_B − T_A) + i R. 포트 A와 B에서 소자로 들어가는 열유량은
Q_A = α T_A i − i² R/2 + K (T_A − T_B), Q_B = −α T_B i − i² R/2 + K (T_B − T_A)다 (v i + Q_A + Q_B = 0).
"""
struct PeltierDevice <: Component
    seebeck_V_K::Float64
    resistance_Ohm::Float64
    thermal_conductance_W_K::Float64

    function PeltierDevice(; seebeck_V_K=220e-6, resistance_Ohm=0.02, thermal_conductance_W_K=1.5e-3)
        return new(finite_electrical_parameter(seebeck_V_K, :seebeck_V_K),
            positive_electrical_parameter(resistance_Ohm, :resistance_Ohm),
            ee_nonnegative_parameter(thermal_conductance_W_K, :thermal_conductance_W_K))
    end
end

port_domains(::PeltierDevice) = (Electrical, Electrical, Thermal, Thermal)
component_internals(::PeltierDevice) = 1
is_linear(::PeltierDevice) = false

@inline function evaluate!(residual, jacobian, component::PeltierDevice, view, point, mode)
    alpha = component.seebeck_V_K
    resistance_Ohm = component.resistance_Ohm
    conductance_W_K = component.thermal_conductance_W_K
    current_A = internal(point, view, 1)
    current_index = view.internals[1]
    temperature_a_K = across(point, view, 3)
    temperature_b_K = across(point, view, 4)
    node_a = port_node(view, 3)
    node_b = port_node(view, 4)

    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1,
        across_difference(point, view) - alpha * (temperature_b_K - temperature_a_K) - current_A * resistance_Ohm)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, current_index, node_a, alpha)
    add_jacobian!(jacobian, current_index, node_b, -alpha)
    add_jacobian!(jacobian, current_index, current_index, -resistance_Ohm)

    half_joule_W = current_A^2 * resistance_Ohm / 2
    add_flow!(residual, view, 3, alpha * temperature_a_K * current_A - half_joule_W +
        conductance_W_K * (temperature_a_K - temperature_b_K))
    add_flow!(residual, view, 4, -alpha * temperature_b_K * current_A - half_joule_W +
        conductance_W_K * (temperature_b_K - temperature_a_K))
    add_jacobian!(jacobian, node_a, node_a, alpha * current_A + conductance_W_K)
    add_jacobian!(jacobian, node_a, node_b, -conductance_W_K)
    add_jacobian!(jacobian, node_a, current_index, alpha * temperature_a_K - current_A * resistance_Ohm)
    add_jacobian!(jacobian, node_b, node_b, -alpha * current_A + conductance_W_K)
    add_jacobian!(jacobian, node_b, node_a, -conductance_W_K)
    add_jacobian!(jacobian, node_b, current_index, -alpha * temperature_b_K - current_A * resistance_Ohm)
    return nothing
end

"""
    StrainGauge(; resistance_Ohm=100, gauge_factor=2)

포트 (+, −)이고 입력은 변형률 ε이다. R = R₀ (1 + K ε) [Ω]이고 내부 미지수는 전류 i다.
"""
struct StrainGauge <: Component
    resistance_Ohm::Float64
    gauge_factor::Float64

    function StrainGauge(; resistance_Ohm=100, gauge_factor=2)
        return new(positive_electrical_parameter(resistance_Ohm, :resistance_Ohm),
            finite_electrical_parameter(gauge_factor, :gauge_factor))
    end
end

port_domains(::StrainGauge) = (Electrical, Electrical)
component_inputs(::StrainGauge) = 1
component_internals(::StrainGauge) = 1
is_linear(::StrainGauge) = false

@inline function evaluate!(residual, jacobian, component::StrainGauge, view, point, mode)
    resistance_Ohm = component.resistance_Ohm * (1 + component.gauge_factor * input(point, view, 1))
    return stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)
end
