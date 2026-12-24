# 코일 전류로 접점을 여닫는 계전기와 SPICE 전압·전류 제어 스위치를 조립한다.

"""
    Relay(; contact=:spst, coil_resistance_Ohm=100, coil_inductance_H=1e-3, pull_in_current_A=0.05,
          drop_out_current_A=0.02, closed_resistance_Ohm=0.01, open_conductance_S=1e-8, initial_current_A=0,
          signed_coil_current=true)

포트는 (코일+, 코일−, 접점…)이다. 접점은 `:spst`이면 (a, b), `:spdt`이면 (공통, 상시 열림, 상시 닫힘)이다.
코일은 R_c i + L_c di/dt = v_coil이고 상태는 코일 전류 i [A]다.
열린 모드 0에서 i ≥ I_pull이면 모드 1 (끌림), 모드 1에서 i ≤ I_drop이면 모드 0이다 (I_drop < I_pull).
Simscape처럼 코일 전류의 부호를 본다 (PC 측정 docs/problems/173 5번): 교류 코일은 음의 반주기에 떨어진다.
`signed_coil_current=false`면 예전처럼 |i|를 쓴다. 모드 1에서 a–b (또는 공통–상시 열림)가, 모드 0에서 공통–상시 닫힘이
닫힌다. 감시 함수는 i − I_pull, i − I_drop이다.
"""
struct Relay <: Component
    contact::Symbol
    coil_resistance_Ohm::Float64
    coil_inductance_H::Float64
    pull_in_current_A::Float64
    drop_out_current_A::Float64
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64
    initial_current_A::Float64
    signed_coil_current::Bool

    function Relay(; contact=:spst, coil_resistance_Ohm=100, coil_inductance_H=1e-3, pull_in_current_A=0.05,
                   drop_out_current_A=0.02, closed_resistance_Ohm=0.01, open_conductance_S=1e-8, initial_current_A=0,
                   signed_coil_current=true)
        if contact !== :spst && contact !== :spdt
            throw(ArgumentError("contact must be :spst or :spdt"))
        end
        coil_resistance_Ohm = positive_electrical_parameter(coil_resistance_Ohm, :coil_resistance_Ohm)
        coil_inductance_H = positive_electrical_parameter(coil_inductance_H, :coil_inductance_H)
        pull_in_current_A = positive_electrical_parameter(pull_in_current_A, :pull_in_current_A)
        drop_out_current_A = positive_electrical_parameter(drop_out_current_A, :drop_out_current_A)
        if drop_out_current_A >= pull_in_current_A
            throw(ArgumentError("drop_out_current_A must be smaller than pull_in_current_A"))
        end
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = positive_electrical_parameter(open_conductance_S, :open_conductance_S)
        initial_current_A = finite_electrical_parameter(initial_current_A, :initial_current_A)
        return new(contact, coil_resistance_Ohm, coil_inductance_H, pull_in_current_A, drop_out_current_A,
            closed_resistance_Ohm, open_conductance_S, initial_current_A, Bool(signed_coil_current))
    end
end

port_domains(component::Relay) = component.contact === :spst ? ntuple(_ -> Electrical, 4) : ntuple(_ -> Electrical, 5)
component_states(::Relay) = 1
component_guards(::Relay) = 2
guard_directions(::Relay) = (0, 0)
initial_states(component::Relay) = [component.initial_current_A]
# 끌림·떨어짐을 판단하는 코일 전류 (Simscape는 부호 그대로, 예전 방식은 절댓값).
@inline relay_coil_measure(component::Relay, current_A) = component.signed_coil_current ? current_A : abs(current_A)

initial_mode(component::Relay) =
    relay_coil_measure(component, component.initial_current_A) >= component.pull_in_current_A ? 1 : 0

function settled_mode(component::Relay, view, point, mode)
    coil_current_A = relay_coil_measure(component, state(point, view, 1))
    if mode == 0
        return coil_current_A >= component.pull_in_current_A ? 1 : 0
    end
    return coil_current_A <= component.drop_out_current_A ? 0 : 1
end

@inline function guards!(values, component::Relay, view, point, mode)
    coil_current_A = relay_coil_measure(component, state(point, view, 1))
    values[view.guards[1]] = coil_current_A - component.pull_in_current_A
    values[view.guards[2]] = coil_current_A - component.drop_out_current_A
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Relay, view, point, mode)
    # 코일 전류는 상태다: 코일+로 i가 들어간다.
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, 0.0, state(point, view, 1))
    closed_conductance_S = 1 / component.closed_resistance_Ohm
    energized_S = mode == 1 ? closed_conductance_S : component.open_conductance_S
    released_S = mode == 1 ? component.open_conductance_S : closed_conductance_S
    ee_stamp_branch!(residual, jacobian, view, point, 3, 4, energized_S)
    if component.contact === :spdt
        ee_stamp_branch!(residual, jacobian, view, point, 3, 5, released_S)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::Relay, view, point, mode)
    coil_voltage_V = across(point, view, 1) - across(point, view, 2)
    coil_current_A = state(point, view, 1)
    dx[view.states[1]] = (coil_voltage_V - component.coil_resistance_Ohm * coil_current_A) / component.coil_inductance_H
    return nothing
end

"""
    SPSTRelay(; kwargs...)

포트 (코일+, 코일−, a, b)의 `Relay`다.
"""
SPSTRelay(; kwargs...) = Relay(; contact=:spst, kwargs...)

"""
    SPDTRelay(; kwargs...)

포트 (코일+, 코일−, 공통, 상시 열림, 상시 닫힘)의 `Relay`다.
"""
SPDTRelay(; kwargs...) = Relay(; contact=:spdt, kwargs...)

"""
    SpiceControlledSwitch(; control=:voltage, threshold=0, hysteresis=0, on_resistance_Ohm=1, off_resistance_Ohm=1e12)

SPICE 제어 스위치다. 포트는 (+, −, c+, c−)다. 제어값 x는 `control = :voltage`이면 v_c = e_c+ − e_c− [V],
`:current`이면 c+로 들어가는 단락 전류 [A]다 (단락의 전압은 0).
모드 0 (꺼짐)에서 x > x_T + x_H이면 모드 1, 모드 1에서 x < x_T − x_H이면 모드 0이다 (x_H ≥ 0).
스위치 전류는 i = (e₊ − e₋)/R다 (R은 모드 1에서 R_on, 모드 0에서 R_off).
"""
struct SpiceControlledSwitch <: Component
    control::Symbol
    threshold::Float64
    hysteresis::Float64
    on_resistance_Ohm::Float64
    off_resistance_Ohm::Float64

    function SpiceControlledSwitch(; control=:voltage, threshold=0, hysteresis=0, on_resistance_Ohm=1,
                                   off_resistance_Ohm=1e12)
        if control !== :voltage && control !== :current
            throw(ArgumentError("control must be :voltage or :current"))
        end
        threshold = finite_electrical_parameter(threshold, :threshold)
        hysteresis = ee_nonnegative_parameter(hysteresis, :hysteresis)
        on_resistance_Ohm = positive_electrical_parameter(on_resistance_Ohm, :on_resistance_Ohm)
        off_resistance_Ohm = positive_electrical_parameter(off_resistance_Ohm, :off_resistance_Ohm)
        return new(control, threshold, hysteresis, on_resistance_Ohm, off_resistance_Ohm)
    end
end

port_domains(::SpiceControlledSwitch) = (Electrical, Electrical, Electrical, Electrical)
component_internals(component::SpiceControlledSwitch) = component.control === :current ? 1 : 0
component_guards(::SpiceControlledSwitch) = 2
guard_directions(::SpiceControlledSwitch) = (0, 0)

@inline function switch_control_value(component::SpiceControlledSwitch, view, point)
    if component.control === :voltage
        return across(point, view, 3) - across(point, view, 4)
    end
    return internal(point, view, 1)
end

function settled_mode(component::SpiceControlledSwitch, view, point, mode)
    control_value = switch_control_value(component, view, point)
    if mode == 0
        return control_value > component.threshold + component.hysteresis ? 1 : 0
    end
    return control_value < component.threshold - component.hysteresis ? 0 : 1
end

@inline function guards!(values, component::SpiceControlledSwitch, view, point, mode)
    control_value = switch_control_value(component, view, point)
    values[view.guards[1]] = control_value - (component.threshold + component.hysteresis)
    values[view.guards[2]] = control_value - (component.threshold - component.hysteresis)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SpiceControlledSwitch, view, point, mode)
    resistance_Ohm = mode == 1 ? component.on_resistance_Ohm : component.off_resistance_Ohm
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, 1 / resistance_Ohm)
    if component.control === :current
        # 제어 단자쌍은 전압 0인 단락이고 그 전류가 내부 미지수다.
        control_current_A = internal(point, view, 1)
        add_flow!(residual, view, 3, control_current_A)
        add_flow!(residual, view, 4, -control_current_A)
        stamp_internal_flow!(jacobian, view, 3, 4, 1, 1.0)
        add_equation!(residual, view, 1, across(point, view, 3) - across(point, view, 4))
        stamp_across_difference!(jacobian, view, 1, 3, 4)
    end
    return nothing
end

"""
    VoltageControlledSwitch(; threshold_V=0, hysteresis_V=0, on_resistance_Ohm=1, off_resistance_Ohm=1e12)

SPICE Voltage-Controlled Switch (`SpiceControlledSwitch`, 전압 제어)다.
"""
function VoltageControlledSwitch(; threshold_V=0, hysteresis_V=0, on_resistance_Ohm=1, off_resistance_Ohm=1e12)
    return SpiceControlledSwitch(; control=:voltage, threshold=threshold_V, hysteresis=hysteresis_V,
        on_resistance_Ohm, off_resistance_Ohm)
end

"""
    CurrentControlledSwitch(; threshold_A=0, hysteresis_A=0, on_resistance_Ohm=1, off_resistance_Ohm=1e12)

SPICE Current-Controlled Switch (`SpiceControlledSwitch`, 전류 제어)다.
"""
function CurrentControlledSwitch(; threshold_A=0, hysteresis_A=0, on_resistance_Ohm=1, off_resistance_Ohm=1e12)
    return SpiceControlledSwitch(; control=:current, threshold=threshold_A, hysteresis=hysteresis_A,
        on_resistance_Ohm, off_resistance_Ohm)
end

"""
    SpiceResistor(; resistance_Ohm=1e3, scale=1, first_coefficient_1_K=0, second_coefficient_1_K2=0,
                  temperature_K=300.15, nominal_temperature_K=300.15)

SPICE Resistor다. 포트 (+, −), i = v/R, R = s R₀ (1 + TC1 ΔT + TC2 ΔT²) [Ω], ΔT = T − T_nom [K]. 식은 Foundation
`Resistor`와 같다. 같은 회로에 `EnvironmentParameters`가 있으면 T는 그 블록의 온도다 (`temperature_K` 키워드 대신 쓴다).
"""
struct SpiceResistor <: Component
    resistance_Ohm::Float64
    # 사용자가 준 키워드 (회로 환경을 받을 때 다시 만드는 데 쓴다).
    keywords::Dict{Symbol, Any}
end

SpiceResistor(; keywords...) = spice_resistor(values(keywords); keywords...)

# `SpiceResistor`의 본체다. `given`은 사용자가 준 키워드 모음이다.
function spice_resistor(::NamedTuple; resistance_Ohm=1e3, scale=1, first_coefficient_1_K=0,
                        second_coefficient_1_K2=0, temperature_K=300.15, nominal_temperature_K=300.15)
    given = ee_resolved_keywords((; resistance_Ohm, scale, first_coefficient_1_K, second_coefficient_1_K2,
        temperature_K, nominal_temperature_K))
    temperature_difference_K = temperature_K - nominal_temperature_K
    factor = 1 + first_coefficient_1_K * temperature_difference_K + second_coefficient_1_K2 * temperature_difference_K^2
    return SpiceResistor(Resistor(scale * resistance_Ohm * factor).resistance_Ohm, given)
end

port_domains(::SpiceResistor) = (Electrical, Electrical)
@inline function evaluate!(residual, jacobian, component::SpiceResistor, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, 1 / component.resistance_Ohm)
end
