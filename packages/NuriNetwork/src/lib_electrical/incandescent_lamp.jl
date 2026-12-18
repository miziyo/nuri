# 필라멘트 온도로 저항이 바뀌는 백열등을 조립한다.

"""
    IncandescentLamp(; cold_resistance_Ohm=0.15, rated_voltage_V=12, rated_current_A=1,
                     temperature_coefficient_1_K=4.5e-3, ambient_temperature_K=298.15,
                     time_constant_s=0.1, initial_temperature_K=ambient_temperature_K)

포트 순서는 (+, −)다. 필라멘트 온도 T [K]를 상태로 쓴다.
저항 R(T) = R₀ (1 + α (T − T₀)) [Ω], 전류 i = v / R(T) [A] (v = e₊ − e₋)다.
열 균형은 C_th dT/dt = v i − (T − T₀) / R_th이다.
정격점 (V_r, I_r)에서 정상 상태가 되도록 R_r = V_r / I_r, T_r = T₀ + (R_r / R₀ − 1) / α,
R_th = (T_r − T₀) / (V_r I_r) [K/W], C_th = τ / R_th [J/K]로 정한다.
R_r > R₀이고 α > 0이어야 한다.
"""
struct IncandescentLamp <: Component
    cold_resistance_Ohm::Float64
    temperature_coefficient_1_K::Float64
    ambient_temperature_K::Float64
    thermal_resistance_K_W::Float64
    heat_capacity_J_K::Float64
    initial_temperature_K::Float64

    function IncandescentLamp(; cold_resistance_Ohm=0.15, rated_voltage_V=12, rated_current_A=1,
                              temperature_coefficient_1_K=4.5e-3, ambient_temperature_K=298.15,
                              time_constant_s=0.1, initial_temperature_K=ambient_temperature_K)
        cold_resistance_Ohm = positive_electrical_parameter(cold_resistance_Ohm, :cold_resistance_Ohm)
        rated_voltage_V = positive_electrical_parameter(rated_voltage_V, :rated_voltage_V)
        rated_current_A = positive_electrical_parameter(rated_current_A, :rated_current_A)
        temperature_coefficient_1_K = positive_electrical_parameter(temperature_coefficient_1_K,
            :temperature_coefficient_1_K)
        ambient_temperature_K = positive_electrical_parameter(ambient_temperature_K, :ambient_temperature_K)
        time_constant_s = positive_electrical_parameter(time_constant_s, :time_constant_s)
        initial_temperature_K = positive_electrical_parameter(initial_temperature_K, :initial_temperature_K)

        # 정격점의 저항과 온도에서 열 저항과 열 용량을 정한다.
        rated_resistance_Ohm = rated_voltage_V / rated_current_A
        if rated_resistance_Ohm <= cold_resistance_Ohm
            throw(ArgumentError("rated_voltage_V / rated_current_A must exceed cold_resistance_Ohm"))
        end
        temperature_rise_K = (rated_resistance_Ohm / cold_resistance_Ohm - 1) / temperature_coefficient_1_K
        thermal_resistance_K_W = temperature_rise_K / (rated_voltage_V * rated_current_A)
        heat_capacity_J_K = time_constant_s / thermal_resistance_K_W
        return new(cold_resistance_Ohm, temperature_coefficient_1_K, ambient_temperature_K,
            thermal_resistance_K_W, heat_capacity_J_K, initial_temperature_K)
    end
end

port_domains(::IncandescentLamp) = (Electrical, Electrical)
component_states(::IncandescentLamp) = 1
initial_states(component::IncandescentLamp) = [component.initial_temperature_K]
is_linear(::IncandescentLamp) = false

"""
    lamp_resistance_Ohm(component, temperature_K)

R(T) = R₀ (1 + α (T − T₀)) [Ω]를 돌려준다.
"""
function lamp_resistance_Ohm(component::IncandescentLamp, temperature_K)
    temperature_rise_K = temperature_K - component.ambient_temperature_K
    return component.cold_resistance_Ohm * (1 + component.temperature_coefficient_1_K * temperature_rise_K)
end

@inline function evaluate!(residual, jacobian, component::IncandescentLamp, view, point, mode)
    # 온도가 주어진 순간에는 선형 저항 i = v / R(T)다.
    resistance_Ohm = lamp_resistance_Ohm(component, state(point, view, 1))
    return evaluate_dissipator!(residual, jacobian, view, point, 1 / resistance_Ohm)
end

@inline function state_derivatives!(dx, component::IncandescentLamp, view, point, mode)
    temperature_K = state(point, view, 1)
    voltage_V = across_difference(point, view)
    heating_W = voltage_V^2 / lamp_resistance_Ohm(component, temperature_K)
    cooling_W = (temperature_K - component.ambient_temperature_K) / component.thermal_resistance_K_W
    dx[view.states[1]] = (heating_W - cooling_W) / component.heat_capacity_J_K
    return nothing
end
