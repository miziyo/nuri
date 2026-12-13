# 상태가 저항을 정하는 멤리스터와 열 저항을 조립한다.

const MEMRISTOR_EPSILON_FRACTION = 1e-4
const MEMRISTOR_EPSILON_CURRENT_A = 1e-6

"""
    Memristor(; resistance_a_Ohm=1, resistance_b_Ohm=100, transition_charge_C=0.01,
              initial_fraction=0, window_exponent=2)

포트 순서는 (+, −)다. 전압 v = e₊ − e₋ [V]와 내부 전류 i [A]는
v − M(ξ) i = 0을 만족한다. M(ξ) = ξ R_a + (1 − ξ) R_b [Ω]다.
상태 ξ는 무차원 A 상태 비율이며, dξ/dt = (i/Q₀) F_clip이다 (Q₀ [C]).
F_clip = (F_g + F_l)/2 + (F_g − F_l)/2 · tanh(i/ε₂),
F_g = 1 − (1 − ξ − √(ξ² + 4ε₁²))^(2p),
F_l = 1 − (ξ − √((1 − ξ)² + 4ε₁²))^(2p)이다.
p는 무차원 양의 정수, ε₁ = 1e-4 (무차원), ε₂ = 1e-6 A다.
"""
struct Memristor <: Component
    resistance_a_Ohm::Float64
    resistance_b_Ohm::Float64
    transition_charge_C::Float64
    initial_fraction::Float64
    window_exponent::Int

    function Memristor(; resistance_a_Ohm=1, resistance_b_Ohm=100, transition_charge_C=0.01,
                        initial_fraction=0, window_exponent=2)
        resistance_a_Ohm = positive_electrical_parameter(resistance_a_Ohm, :resistance_a_Ohm)
        resistance_b_Ohm = positive_electrical_parameter(resistance_b_Ohm, :resistance_b_Ohm)
        transition_charge_C = positive_electrical_parameter(transition_charge_C, :transition_charge_C)
        initial_fraction = finite_electrical_parameter(initial_fraction, :initial_fraction)
        if initial_fraction < 0 || initial_fraction > 1
            throw(ArgumentError("initial_fraction must be between 0 and 1"))
        end
        exponent = finite_electrical_parameter(window_exponent, :window_exponent)
        if exponent <= 0 || !isinteger(window_exponent) || window_exponent > typemax(Int)
            throw(ArgumentError("window_exponent must be a positive integer representable as Int"))
        end
        return new(resistance_a_Ohm, resistance_b_Ohm, transition_charge_C, initial_fraction, Int(window_exponent))
    end
end

port_domains(::Memristor) = (Electrical, Electrical)
component_states(::Memristor) = 1
component_internals(::Memristor) = 1
is_linear(::Memristor) = false
initial_states(component::Memristor) = [component.initial_fraction]

@inline function evaluate!(residual, jacobian, component::Memristor, view, point, mode)
    fraction = state(point, view, 1)
    resistance_Ohm = fraction * component.resistance_a_Ohm + (1 - fraction) * component.resistance_b_Ohm
    return stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)
end

@inline function state_derivatives!(dx, component::Memristor, view, point, mode)
    fraction = state(point, view, 1)
    current_A = internal(point, view, 1)

    # 두 방향의 창을 계산하고 전류 부호 주변에서 매끄럽게 섞는다.
    complement = 1 - fraction
    smoothing_squared = 4 * MEMRISTOR_EPSILON_FRACTION^2
    even_exponent = 2 * unsigned(component.window_exponent)
    growth_window = 1 - (1 - fraction - sqrt(fraction^2 + smoothing_squared))^even_exponent
    loss_window = 1 - (fraction - sqrt(complement^2 + smoothing_squared))^even_exponent
    direction = tanh(current_A / MEMRISTOR_EPSILON_CURRENT_A)
    window = (growth_window + loss_window) / 2 + (growth_window - loss_window) / 2 * direction
    dx[view.states[1]] = current_A / component.transition_charge_C * window
    return nothing
end

"""
    ElectricalThermalResistor(; nominal_resistance_Ohm=1, reference_temperature_K=298.15,
                    temperature_coefficient_1_K=50e-6, parameterization=:time_constant,
                    time_constant_s=10, dissipation_factor_W_K=1e-3, mass_kg=2.6316e-5,
                    specific_heat_J_kg_K=380, initial_temperature_K=300)

포트 순서는 (+, −, H)다. 내부 미지수는 + 포트로 들어가는 전류 i [A]와
H 포트로 들어가는 열유량 Q [W]다. 식은 v − R i = 0 (v = e₊ − e₋ [V])과
e_H − T = 0 (온도 상태 T [K])이다.
R_dem = R₀ (1 + α (T − T₀)) [Ω]에서 R₀ [Ω], α [1/K], T₀ [K]를 쓴다.
R_dem > 0이면 모드 1에서 R = R_dem, 그 밖에는 모드 0에서 R = 0이다.
초기 모드는 1이며 감시 함수 g = R_dem은 양쪽 방향의 교차를 검출한다.
mc dT/dt = Q + R i²에서 열 용량 mc [J/K]는 `:time_constant`이면 τ [s]와
K_d [W/K]의 곱이고, `:mass`이면 m [kg]과 c_p [J/(kg·K)]의 곱이다.
"""
struct ElectricalThermalResistor <: Component
    nominal_resistance_Ohm::Float64
    reference_temperature_K::Float64
    temperature_coefficient_1_K::Float64
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64

    function ElectricalThermalResistor(; nominal_resistance_Ohm=1, reference_temperature_K=298.15,
                             temperature_coefficient_1_K=50e-6, parameterization=:time_constant,
                             time_constant_s=10, dissipation_factor_W_K=1e-3, mass_kg=2.6316e-5,
                             specific_heat_J_kg_K=380, initial_temperature_K=300)
        nominal_resistance_Ohm = positive_electrical_parameter(nominal_resistance_Ohm, :nominal_resistance_Ohm)
        reference_temperature_K = positive_electrical_parameter(reference_temperature_K, :reference_temperature_K)
        temperature_coefficient_1_K = finite_electrical_parameter(temperature_coefficient_1_K,
            :temperature_coefficient_1_K)
        time_constant_s = positive_electrical_parameter(time_constant_s, :time_constant_s)
        dissipation_factor_W_K = positive_electrical_parameter(dissipation_factor_W_K, :dissipation_factor_W_K)
        mass_kg = positive_electrical_parameter(mass_kg, :mass_kg)
        specific_heat_J_kg_K = positive_electrical_parameter(specific_heat_J_kg_K, :specific_heat_J_kg_K)
        initial_temperature_K = positive_electrical_parameter(initial_temperature_K, :initial_temperature_K)

        if parameterization === :time_constant
            heat_capacity_J_K = time_constant_s * dissipation_factor_W_K
        elseif parameterization === :mass
            heat_capacity_J_K = mass_kg * specific_heat_J_kg_K
        else
            throw(ArgumentError("parameterization must be :time_constant or :mass"))
        end
        return new(nominal_resistance_Ohm, reference_temperature_K, temperature_coefficient_1_K,
            heat_capacity_J_K, initial_temperature_K)
    end
end

port_domains(::ElectricalThermalResistor) = (Electrical, Electrical, Thermal)
component_states(::ElectricalThermalResistor) = 1
component_internals(::ElectricalThermalResistor) = 2
component_guards(::ElectricalThermalResistor) = 1
guard_directions(::ElectricalThermalResistor) = (0,)
initial_mode(::ElectricalThermalResistor) = 1
next_mode(::ElectricalThermalResistor, mode, guard) = 1 - mode
momentum_states(::ElectricalThermalResistor) = (1,)
is_linear(::ElectricalThermalResistor) = false
initial_states(component::ElectricalThermalResistor) = [component.initial_temperature_K]

@inline function demanded_resistance_Ohm(component::ElectricalThermalResistor, temperature_K)
    temperature_difference_K = temperature_K - component.reference_temperature_K
    return component.nominal_resistance_Ohm * (1 + component.temperature_coefficient_1_K * temperature_difference_K)
end

function settled_mode(component::ElectricalThermalResistor, view, point, mode)
    return demanded_resistance_Ohm(component, state(point, view, 1)) > 0 ? 1 : 0
end

@inline function guards!(values, component::ElectricalThermalResistor, view, point, mode)
    values[view.guards[1]] = demanded_resistance_Ohm(component, state(point, view, 1))
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ElectricalThermalResistor, view, point, mode)
    temperature_K = state(point, view, 1)
    resistance_Ohm = mode == 1 ? demanded_resistance_Ohm(component, temperature_K) : 0.0
    stamp_resistive_equation!(residual, jacobian, view, point, resistance_Ohm)

    # H 절점 온도를 상태에 묶고 그 절점의 열유량을 내부 미지수로 구한다.
    heat_flow_W = internal(point, view, 2)
    heat_flow_index = view.internals[2]
    thermal_node = port_node(view, 3)
    add_flow!(residual, view, 3, heat_flow_W)
    add_jacobian!(jacobian, thermal_node, heat_flow_index, 1.0)
    add_equation!(residual, view, 2, across(point, view, 3) - temperature_K)
    add_jacobian!(jacobian, heat_flow_index, thermal_node, 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::ElectricalThermalResistor, view, point, mode)
    temperature_K = state(point, view, 1)
    resistance_Ohm = mode == 1 ? demanded_resistance_Ohm(component, temperature_K) : 0.0
    current_A = internal(point, view, 1)
    heat_flow_W = internal(point, view, 2)
    joule_heating_W = resistance_Ohm * current_A^2
    dx[view.states[1]] = (heat_flow_W + joule_heating_W) / component.heat_capacity_J_K
    return nothing
end
