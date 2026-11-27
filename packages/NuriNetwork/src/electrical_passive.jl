# 저항과 전기 에너지 저장 부품의 식을 조립한다.

"""
    Resistor(; resistance_Ohm=1)

v = v₊ − v₋ [V], i = v/R [A]인 저항이다. R [Ω]은 양수다.
`Resistor(resistance_Ohm)`으로도 저항을 지정할 수 있다.
"""
struct Resistor <: Component
    resistance_Ohm::Float64

    function Resistor(resistance_Ohm)
        resistance = Float64(resistance_Ohm)
        if resistance <= 0 || isnan(resistance)
            throw(ArgumentError("resistance_Ohm must be positive"))
        end
        return new(resistance)
    end
end

Resistor(; resistance_Ohm=1) = Resistor(resistance_Ohm)

port_domains(::Resistor) = (Electrical, Electrical)
@inline function evaluate!(F, J, component::Resistor, view, p, mode)
    return evaluate_dissipator!(F, J, view, p, 1 / component.resistance_Ohm)
end

"""
    Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=1e-6, parallel_conductance_S=0, initial_voltage_V=0)

단자 전압 v = r i + v_c [V], 전류 i = c dv_c/dt + g v_c [A]다.
상태 v_c의 처음 값은 initial_voltage_V이며, c [F] > 0, r [Ω] ≥ 0, g [S] ≥ 0이다.
"""
struct Capacitor <: Component
    capacitance_F::Float64
    series_resistance_Ohm::Float64
    parallel_conductance_S::Float64
    initial_voltage_V::Float64

    function Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=1e-6, parallel_conductance_S=0, initial_voltage_V=0)
        if capacitance_F <= 0 || isnan(capacitance_F)
            throw(ArgumentError("capacitance_F must be positive"))
        end
        check_parasitics(series_resistance_Ohm, parallel_conductance_S)
        return new(capacitance_F, series_resistance_Ohm, parallel_conductance_S, initial_voltage_V)
    end
end

function check_parasitics(series_resistance_Ohm, parallel_conductance_S)
    if series_resistance_Ohm < 0 || isnan(series_resistance_Ohm)
        throw(ArgumentError("series_resistance_Ohm must be nonnegative"))
    end
    if parallel_conductance_S < 0 || isnan(parallel_conductance_S)
        throw(ArgumentError("parallel_conductance_S must be nonnegative"))
    end
    return nothing
end

port_domains(::Capacitor) = (Electrical, Electrical)
component_states(::Capacitor) = 1
component_internals(::Capacitor) = 1
initial_states(component::Capacitor) = [component.initial_voltage_V]

@inline function evaluate!(F, J, component::Capacitor, view, p, mode)
    return evaluate_across_store!(F, J, view, p, component.series_resistance_Ohm)
end

@inline function state_derivatives!(dx, component::Capacitor, view, p, mode)
    leakage_A = component.parallel_conductance_S * state(p, view, 1)
    dx[view.states[1]] = (internal(p, view, 1) - leakage_A) / component.capacitance_F
    return nothing
end

"""
    Inductor(; inductance_H=1e-6, series_resistance_Ohm=0, parallel_conductance_S=1e-9, initial_current_A=0)

단자 전압 v = r i_L + l di_L/dt [V], 전류 i = g v + i_L [A]다.
상태 i_L의 처음 값은 initial_current_A이며, l [H] > 0, r [Ω] ≥ 0, g [S] ≥ 0이다.
"""
struct Inductor <: Component
    inductance_H::Float64
    series_resistance_Ohm::Float64
    parallel_conductance_S::Float64
    initial_current_A::Float64

    function Inductor(; inductance_H=1e-6, series_resistance_Ohm=0, parallel_conductance_S=1e-9, initial_current_A=0)
        if inductance_H <= 0 || isnan(inductance_H)
            throw(ArgumentError("inductance_H must be positive"))
        end
        check_parasitics(series_resistance_Ohm, parallel_conductance_S)
        return new(inductance_H, series_resistance_Ohm, parallel_conductance_S, initial_current_A)
    end
end

port_domains(::Inductor) = (Electrical, Electrical)
component_states(::Inductor) = 1
initial_states(component::Inductor) = [component.initial_current_A]

@inline function evaluate!(F, J, component::Inductor, view, p, mode)
    return evaluate_through_store!(F, J, view, p, component.parallel_conductance_S)
end

@inline function state_derivatives!(dx, component::Inductor, view, p, mode)
    series_drop_V = component.series_resistance_Ohm * state(p, view, 1)
    dx[view.states[1]] = (across_difference(p, view) - series_drop_V) / component.inductance_H
    return nothing
end
