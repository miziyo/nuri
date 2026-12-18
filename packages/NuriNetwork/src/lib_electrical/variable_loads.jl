# 작업 310f: 입력 신호로 전력이 정해지는 3상 가변 부하 (Wye·Delta-Connected Variable Load, Wye-Connected Variable
# Load (lagging)).
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 정격 선간 전압 V_rated (rms)에서 입력 전력을 끌어가도록
# 저항 (와 인덕턴스)을 정한다. 입력이 최솟값보다 작으면 최솟값을 쓴다.

"""
    VariableLoadThreePhase(; connection=:wye, rated_voltage_V=24e3, minimum_power_W=1e3)

Simscape Electrical Wye-Connected Variable Load (`connection=:wye`, 포트 a, b, c, n)와 Delta-Connected Variable
Load (`:delta`, 포트 a, b, c)다. 입력은 3상 유효 전력 P [W]다. 상 저항은

    Y:  R = V_rated² / max(P, P_min),   i_k = (v_k − v_n)/R
    Δ:  R = 3 V_rated² / max(P, P_min), 다리 a-b, b-c, c-a

이다.
"""
struct VariableLoadThreePhase <: Component
    delta::Bool
    rated_voltage_V::Float64
    minimum_power_W::Float64
end

function VariableLoadThreePhase(; connection=:wye, rated_voltage_V=24e3, minimum_power_W=1e3)
    if connection ∉ (:wye, :delta)
        throw(ArgumentError("connection must be :wye or :delta"))
    end
    return VariableLoadThreePhase(connection == :delta, ee_positive_parameter(rated_voltage_V, :rated_voltage_V),
        ee_positive_parameter(minimum_power_W, :minimum_power_W))
end

port_domains(component::VariableLoadThreePhase) = ntuple(_ -> Electrical, component.delta ? 3 : 4)
component_inputs(::VariableLoadThreePhase) = 1
is_linear(::VariableLoadThreePhase) = false

"""
    variable_load_conductance(component, power_W)

상 (다리) 컨덕턴스 G = max(P, P_min)/V_rated² (Y) 또는 max(P, P_min)/(3 V_rated²) (Δ) [S].
"""
function variable_load_conductance(component::VariableLoadThreePhase, power_W)
    conductance_S = max(power_W, component.minimum_power_W) / component.rated_voltage_V^2
    if component.delta
        return conductance_S / 3
    end
    return conductance_S
end

@inline function evaluate!(residual, jacobian, component::VariableLoadThreePhase, view, point, mode)
    conductance_S = variable_load_conductance(component, input(point, view, 1))
    if component.delta
        ee_stamp_branch!(residual, jacobian, view, point, 1, 2, conductance_S)
        ee_stamp_branch!(residual, jacobian, view, point, 2, 3, conductance_S)
        ee_stamp_branch!(residual, jacobian, view, point, 3, 1, conductance_S)
        return nothing
    end
    for phase in 1:3
        ee_stamp_branch!(residual, jacobian, view, point, phase, 4, conductance_S)
    end
    return nothing
end

"""
    VariableLoadLaggingThreePhase(; rated_voltage_V=24e3, frequency_Hz=60, minimum_power_W=1e3,
                                  minimum_reactive_power_VA=1e3, parasitic_conductance_S=1e-6)

Simscape Electrical Wye-Connected Variable Load (lagging)다. 포트 (a, b, c, n), 입력 (P [W], Q [var]).
상마다 직렬 R-L에 병렬 기생 컨덕턴스 G가 붙는다. P̂ = max(P, P_min), Q̂ = max(Q, Q_min)에서

    R = P̂ V_rated² / (P̂² + Q̂²),   L = Q̂ V_rated² / (2π f (P̂² + Q̂²))

이다. 인덕터는 쇄교 자속 φ = L i를 상태로 써서 v = d(L i)/dt + R i를 따른다 (문서의 L(i) = φ(i)/i 정의):
dφ_k/dt = v_k − v_n − R φ_k/L, 단자 전류 i_k = φ_k/L + G (v_k − v_n). 처음 자속은 0이다.
"""
struct VariableLoadLaggingThreePhase <: Component
    rated_voltage_V::Float64
    frequency_Hz::Float64
    minimum_power_W::Float64
    minimum_reactive_power_VA::Float64
    parasitic_conductance_S::Float64
end

function VariableLoadLaggingThreePhase(; rated_voltage_V=24e3, frequency_Hz=60, minimum_power_W=1e3,
        minimum_reactive_power_VA=1e3, parasitic_conductance_S=1e-6)
    return VariableLoadLaggingThreePhase(ee_positive_parameter(rated_voltage_V, :rated_voltage_V),
        ee_positive_parameter(frequency_Hz, :frequency_Hz), ee_positive_parameter(minimum_power_W, :minimum_power_W),
        ee_positive_parameter(minimum_reactive_power_VA, :minimum_reactive_power_VA),
        ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end

port_domains(::VariableLoadLaggingThreePhase) = ntuple(_ -> Electrical, 4)
component_inputs(::VariableLoadLaggingThreePhase) = 2
component_states(::VariableLoadLaggingThreePhase) = 3
initial_states(::VariableLoadLaggingThreePhase) = zeros(3)

"""
    variable_load_lagging_rl(component, power_W, reactive_power_VA)

입력 (P, Q)에서 상 직렬 (R [Ω], L [H])를 구한다. 식은 `VariableLoadLaggingThreePhase`를 본다.
"""
function variable_load_lagging_rl(component::VariableLoadLaggingThreePhase, power_W, reactive_power_VA)
    power = max(power_W, component.minimum_power_W)
    reactive = max(reactive_power_VA, component.minimum_reactive_power_VA)
    scale = component.rated_voltage_V^2 / (power^2 + reactive^2)
    return power * scale, reactive * scale / (2pi * component.frequency_Hz)
end

@inline function evaluate!(residual, jacobian, component::VariableLoadLaggingThreePhase, view, point, mode)
    _, inductance_H = variable_load_lagging_rl(component, input(point, view, 1), input(point, view, 2))
    for phase in 1:3
        coil_A = state(point, view, phase) / inductance_H
        ee_stamp_branch!(residual, jacobian, view, point, phase, 4, component.parasitic_conductance_S, coil_A)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::VariableLoadLaggingThreePhase, view, point, mode)
    resistance_Ohm, inductance_H = variable_load_lagging_rl(component, input(point, view, 1), input(point, view, 2))
    for phase in 1:3
        coil_A = state(point, view, phase) / inductance_H
        voltage_V = across(point, view, phase) - across(point, view, 4)
        dx[view.states[phase]] = voltage_V - resistance_Ohm * coil_A
    end
    return nothing
end
