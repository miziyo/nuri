# 입력으로 값이 바뀌는 커패시터, 인덕터, 퍼텐쇼미터 (Simscape Electrical Passive)를 조립한다.

"""
    VariableCapacitor(; minimum_capacitance_F=1e-9, series_resistance_Ohm=0,
                      parallel_conductance_S=0, initial_charge_C=0)

포트 순서는 (+, −)다. 입력은 정전 용량 C [F]다. 전하 Q [C]를 상태로 쓴다.
유효 용량 C_eff = max(C, C_min) [F], 내부 전압 v_c = Q / C_eff [V]다.
단자 전압 v = e₊ − e₋ = r i + v_c [V]이고 dQ/dt = i − g v_c다.
i [A]는 + 포트로 들어가는 전류 (내부 미지수), r [Ω] ≥ 0, g [S] ≥ 0이다.
전하 식이라서 C가 바뀌면 i = C dv_c/dt + v_c dC/dt가 된다.
"""
struct VariableCapacitor <: Component
    minimum_capacitance_F::Float64
    series_resistance_Ohm::Float64
    parallel_conductance_S::Float64
    initial_charge_C::Float64

    function VariableCapacitor(; minimum_capacitance_F=1e-9, series_resistance_Ohm=0,
                               parallel_conductance_S=0, initial_charge_C=0)
        minimum_capacitance_F = positive_electrical_parameter(minimum_capacitance_F, :minimum_capacitance_F)
        series_resistance_Ohm = ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm)
        parallel_conductance_S = ee_nonnegative_parameter(parallel_conductance_S, :parallel_conductance_S)
        initial_charge_C = finite_electrical_parameter(initial_charge_C, :initial_charge_C)
        return new(minimum_capacitance_F, series_resistance_Ohm, parallel_conductance_S, initial_charge_C)
    end
end

port_domains(::VariableCapacitor) = (Electrical, Electrical)
component_states(::VariableCapacitor) = 1
component_internals(::VariableCapacitor) = 1
component_inputs(::VariableCapacitor) = 1
initial_states(component::VariableCapacitor) = [component.initial_charge_C]

@inline function capacitor_voltage_V(component::VariableCapacitor, view, point)
    effective_capacitance_F = max(input(point, view, 1), component.minimum_capacitance_F)
    return state(point, view, 1) / effective_capacitance_F
end

@inline function evaluate!(residual, jacobian, component::VariableCapacitor, view, point, mode)
    # v − r i − v_c = 0. v_c는 상태와 입력으로 정해지므로 z의 계수는 일정하다.
    internal_voltage_V = capacitor_voltage_V(component, view, point)
    series_drop_V = component.series_resistance_Ohm * internal(point, view, 1)
    evaluate_across_source!(residual, jacobian, view, point, series_drop_V + internal_voltage_V)
    current_index = view.internals[1]
    add_jacobian!(jacobian, current_index, current_index, -component.series_resistance_Ohm)
    return nothing
end

@inline function state_derivatives!(dx, component::VariableCapacitor, view, point, mode)
    # dQ/dt = i − g v_c.
    leakage_A = component.parallel_conductance_S * capacitor_voltage_V(component, view, point)
    dx[view.states[1]] = internal(point, view, 1) - leakage_A
    return nothing
end

"""
    VariableInductor(; minimum_inductance_H=1e-9, series_resistance_Ohm=0,
                     parallel_conductance_S=0, initial_flux_Wb=0)

포트 순서는 (+, −)다. 입력은 인덕턴스 L [H]다. 쇄교 자속 Φ [Wb]를 상태로 쓴다.
유효 인덕턴스 L_eff = max(L, L_min) [H], 코일 전류 i_L = Φ / L_eff [A]다.
단자 전류 i = i_L + g v [A], dΦ/dt = v − r i_L [V]다 (v = e₊ − e₋).
자속 식이라서 L이 바뀌면 v = L di_L/dt + i_L dL/dt + r i_L이 된다.
"""
struct VariableInductor <: Component
    minimum_inductance_H::Float64
    series_resistance_Ohm::Float64
    parallel_conductance_S::Float64
    initial_flux_Wb::Float64

    function VariableInductor(; minimum_inductance_H=1e-9, series_resistance_Ohm=0,
                              parallel_conductance_S=0, initial_flux_Wb=0)
        minimum_inductance_H = positive_electrical_parameter(minimum_inductance_H, :minimum_inductance_H)
        series_resistance_Ohm = ee_nonnegative_parameter(series_resistance_Ohm, :series_resistance_Ohm)
        parallel_conductance_S = ee_nonnegative_parameter(parallel_conductance_S, :parallel_conductance_S)
        initial_flux_Wb = finite_electrical_parameter(initial_flux_Wb, :initial_flux_Wb)
        return new(minimum_inductance_H, series_resistance_Ohm, parallel_conductance_S, initial_flux_Wb)
    end
end

port_domains(::VariableInductor) = (Electrical, Electrical)
component_states(::VariableInductor) = 1
component_inputs(::VariableInductor) = 1
initial_states(component::VariableInductor) = [component.initial_flux_Wb]

@inline function coil_current_A(component::VariableInductor, view, point)
    effective_inductance_H = max(input(point, view, 1), component.minimum_inductance_H)
    return state(point, view, 1) / effective_inductance_H
end

@inline function evaluate!(residual, jacobian, component::VariableInductor, view, point, mode)
    # i = i_L + g v.
    current_A = coil_current_A(component, view, point)
    return evaluate_dissipator!(residual, jacobian, view, point, component.parallel_conductance_S, current_A)
end

@inline function state_derivatives!(dx, component::VariableInductor, view, point, mode)
    # dΦ/dt = v − r i_L.
    series_drop_V = component.series_resistance_Ohm * coil_current_A(component, view, point)
    dx[view.states[1]] = across_difference(point, view) - series_drop_V
    return nothing
end

"""
    Potentiometer(; resistance_Ohm=1e3, minimum_resistance_Ohm=1e-3, additive_minimum=true)

포트 순서는 (+, −, W)다. 입력은 와이퍼 위치 비율 x (무차원)이고 [0, 1]로 자른다.
Simscape처럼 잔류 저항은 더해진다 (PC 측정 docs/problems/173 6번): R₁ = R_min + x (R − 2R_min),
R₂ = R_min + (1 − x)(R − 2R_min) [Ω]. `additive_minimum=false`면 예전 R₁ = max(x R, R_min), R₂ = max((1 − x) R, R_min)이다.
각 가지 전류는 i₁ = (e₊ − e_W)/R₁, i₂ = (e_W − e₋)/R₂ [A]다.
"""
struct Potentiometer <: Component
    resistance_Ohm::Float64
    minimum_resistance_Ohm::Float64
    additive_minimum::Bool

    function Potentiometer(; resistance_Ohm=1e3, minimum_resistance_Ohm=1e-3, additive_minimum=true)
        resistance_Ohm = positive_electrical_parameter(resistance_Ohm, :resistance_Ohm)
        minimum_resistance_Ohm = positive_electrical_parameter(minimum_resistance_Ohm, :minimum_resistance_Ohm)
        if additive_minimum && 2 * minimum_resistance_Ohm >= resistance_Ohm
            throw(ArgumentError("minimum_resistance_Ohm must be less than half of resistance_Ohm"))
        end
        return new(resistance_Ohm, minimum_resistance_Ohm, Bool(additive_minimum))
    end
end

port_domains(::Potentiometer) = (Electrical, Electrical, Electrical)
component_inputs(::Potentiometer) = 1
is_linear(::Potentiometer) = false

"""
    potentiometer_resistances(component, wiper_fraction)

와이퍼 위치 x를 [0, 1]로 자르고 (R₁, R₂) [Ω]를 돌려준다 (식은 `Potentiometer`).
"""
function potentiometer_resistances(component::Potentiometer, wiper_fraction)
    fraction = clamp(wiper_fraction, 0.0, 1.0)
    if component.additive_minimum
        track_Ohm = component.resistance_Ohm - 2 * component.minimum_resistance_Ohm
        return component.minimum_resistance_Ohm + fraction * track_Ohm,
            component.minimum_resistance_Ohm + (1 - fraction) * track_Ohm
    end
    upper_Ohm = max(fraction * component.resistance_Ohm, component.minimum_resistance_Ohm)
    lower_Ohm = max((1 - fraction) * component.resistance_Ohm, component.minimum_resistance_Ohm)
    return upper_Ohm, lower_Ohm
end

@inline function evaluate!(residual, jacobian, component::Potentiometer, view, point, mode)
    upper_Ohm, lower_Ohm = potentiometer_resistances(component, input(point, view, 1))
    # + → W 가지와 W → − 가지.
    ee_stamp_branch!(residual, jacobian, view, point, 1, 3, 1 / upper_Ohm)
    ee_stamp_branch!(residual, jacobian, view, point, 3, 2, 1 / lower_Ohm)
    return nothing
end
