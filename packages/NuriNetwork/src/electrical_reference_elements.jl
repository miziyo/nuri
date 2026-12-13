# 절대 기준에 연결되는 저장 소자와 전류가 흐르지 않는 소자를 정의한다.

function finite_electrical_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a finite real number"))
    end
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$name must be finite"))
    end
    return parameter
end

"""
    FloatingReference(; capacitance_F=1e-6, parasitic_conductance_S=0)

포트는 n 하나다. 절대 기준으로 들어가는 전류는 i = C dv/dt + G v [A]다.
상태 v = eₙ [V]의 처음 값은 0 V다. C [F] > 0, G [S] ≥ 0이다.
"""
struct FloatingReference <: Component
    capacitance_F::Float64
    parasitic_conductance_S::Float64

    function FloatingReference(; capacitance_F=1e-6, parasitic_conductance_S=0)
        capacitance = finite_electrical_parameter(capacitance_F, :capacitance_F)
        conductance = finite_electrical_parameter(parasitic_conductance_S, :parasitic_conductance_S)
        if capacitance <= 0
            throw(ArgumentError("capacitance_F must be positive"))
        end
        if conductance < 0
            throw(ArgumentError("parasitic_conductance_S must be nonnegative"))
        end
        return new(capacitance, conductance)
    end
end

port_domains(::FloatingReference) = (Electrical,)
component_states(::FloatingReference) = 1
component_internals(::FloatingReference) = 1
initial_states(::FloatingReference) = [0.0]

@inline function evaluate!(residual, jacobian, ::FloatingReference, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::FloatingReference, view, point, mode)
    current_A = internal(point, view, 1)
    voltage_V = state(point, view, 1)
    leakage_A = component.parasitic_conductance_S * voltage_V
    dx[view.states[1]] = (current_A - leakage_A) / component.capacitance_F
    return nothing
end

"""
    InfiniteResistance()

포트 순서는 (+, −)다. 두 포트 사이의 전류는 i = 0 [A]다.
"""
struct InfiniteResistance <: Component end

port_domains(::InfiniteResistance) = (Electrical, Electrical)
evaluate!(residual, jacobian, ::InfiniteResistance, view, point, mode) = nothing

"""
    OpenCircuit()

포트는 n 하나다. 이 포트로 들어가는 전류는 i = 0 [A]다.
"""
struct OpenCircuit <: Component end

port_domains(::OpenCircuit) = (Electrical,)
evaluate!(residual, jacobian, ::OpenCircuit, view, point, mode) = nothing
