# 3상 전류·전압 센서와 일률 센서 (Simscape Electrical Sensors & Transducers)를 조립한다.

# 포트 a에서 b로 흐르는 전류를 내부 미지수 k로 두고 e_a − e_b = 0인 단락을 조립한다.
@inline function ee_stamp_short!(residual, jacobian, view, point, port_a, port_b, k)
    current_A = internal(point, view, k)
    add_flow!(residual, view, port_a, current_A)
    add_flow!(residual, view, port_b, -current_A)
    stamp_internal_flow!(jacobian, view, port_a, port_b, k, 1.0)
    add_equation!(residual, view, k, across(point, view, port_a) - across(point, view, port_b))
    stamp_across_difference!(jacobian, view, k, port_a, port_b)
    return current_A
end

"""
    ThreePhaseCurrentSensor()

포트 (a1, b1, c1, a2, b2, c2)다. 상마다 1 → 2 단락이고 출력은 (i_a, i_b, i_c) [A]다.
"""
struct ThreePhaseCurrentSensor <: Component end

port_domains(::ThreePhaseCurrentSensor) = ntuple(_ -> Electrical, 6)
component_internals(::ThreePhaseCurrentSensor) = 3
component_outputs(::ThreePhaseCurrentSensor) = 3

@inline function evaluate!(residual, jacobian, ::ThreePhaseCurrentSensor, view, point, mode)
    for phase in 1:3
        ee_stamp_short!(residual, jacobian, view, point, phase, phase + 3, phase)
    end
    return nothing
end

@inline function component_outputs!(y, ::ThreePhaseCurrentSensor, view, point, mode)
    for phase in 1:3
        y[view.outputs[phase]] = internal(point, view, phase)
    end
    return nothing
end

"""
    ThreePhaseCurrentVoltageSensor()

포트 (a1, b1, c1, a2, b2, c2)다. 상마다 1 → 2 단락이다.
출력은 (i_a, i_b, i_c) [A]와 기준 절점에 대한 상 전압 (v_a, v_b, v_c) [V]다 (1 쪽 포트).
"""
struct ThreePhaseCurrentVoltageSensor <: Component end

port_domains(::ThreePhaseCurrentVoltageSensor) = ntuple(_ -> Electrical, 6)
component_internals(::ThreePhaseCurrentVoltageSensor) = 3
component_outputs(::ThreePhaseCurrentVoltageSensor) = 6

@inline function evaluate!(residual, jacobian, ::ThreePhaseCurrentVoltageSensor, view, point, mode)
    for phase in 1:3
        ee_stamp_short!(residual, jacobian, view, point, phase, phase + 3, phase)
    end
    return nothing
end

@inline function component_outputs!(y, ::ThreePhaseCurrentVoltageSensor, view, point, mode)
    for phase in 1:3
        y[view.outputs[phase]] = internal(point, view, phase)
        y[view.outputs[phase + 3]] = across(point, view, phase)
    end
    return nothing
end

"""
    LineVoltageSensor()

포트 (a, b, c)다. 전류는 흐르지 않고 출력은 선간 전압 (v_ab, v_bc, v_ca) [V]다.
"""
struct LineVoltageSensor <: Component end

port_domains(::LineVoltageSensor) = (Electrical, Electrical, Electrical)
component_outputs(::LineVoltageSensor) = 3
evaluate!(residual, jacobian, ::LineVoltageSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::LineVoltageSensor, view, point, mode)
    voltage_a = across(point, view, 1)
    voltage_b = across(point, view, 2)
    voltage_c = across(point, view, 3)
    y[view.outputs[1]] = voltage_a - voltage_b
    y[view.outputs[2]] = voltage_b - voltage_c
    y[view.outputs[3]] = voltage_c - voltage_a
    return nothing
end

"""
    PhaseVoltageSensor()

포트 (a, b, c, n)이다. 전류는 흐르지 않고 출력은 중성점에 대한 상 전압 (v_a − v_n, v_b − v_n, v_c − v_n) [V]다.
"""
struct PhaseVoltageSensor <: Component end

port_domains(::PhaseVoltageSensor) = (Electrical, Electrical, Electrical, Electrical)
component_outputs(::PhaseVoltageSensor) = 3
evaluate!(residual, jacobian, ::PhaseVoltageSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::PhaseVoltageSensor, view, point, mode)
    neutral_V = across(point, view, 4)
    for phase in 1:3
        y[view.outputs[phase]] = across(point, view, phase) - neutral_V
    end
    return nothing
end

"""
    ElectricalPowerSensor()

포트 (+I, −I, +V, −V)다. +I → −I는 전류 i [A]가 흐르는 단락이고 +V, −V는 전압 v [V]만 잰다.
출력은 순시 일률 P = v i [W]다.
"""
struct ElectricalPowerSensor <: Component end

port_domains(::ElectricalPowerSensor) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::ElectricalPowerSensor) = 1
component_outputs(::ElectricalPowerSensor) = 1

@inline function evaluate!(residual, jacobian, ::ElectricalPowerSensor, view, point, mode)
    ee_stamp_short!(residual, jacobian, view, point, 1, 2, 1)
    return nothing
end

@inline function component_outputs!(y, ::ElectricalPowerSensor, view, point, mode)
    voltage_V = across(point, view, 3) - across(point, view, 4)
    y[view.outputs[1]] = voltage_V * internal(point, view, 1)
    return nothing
end

"""
    ThreePhasePowerSensor()

포트 (a1, b1, c1, a2, b2, c2)다. 상마다 1 → 2 단락이고 상 전압은 기준 절점에 대한 1 쪽 전압이다.
출력은 순시 유효 일률 P = v_a i_a + v_b i_b + v_c i_c [W]와
순시 무효 일률 Q = ((v_b − v_c) i_a + (v_c − v_a) i_b + (v_a − v_b) i_c)/√3 [var]이다.
"""
struct ThreePhasePowerSensor <: Component end

port_domains(::ThreePhasePowerSensor) = ntuple(_ -> Electrical, 6)
component_internals(::ThreePhasePowerSensor) = 3
component_outputs(::ThreePhasePowerSensor) = 2

@inline function evaluate!(residual, jacobian, ::ThreePhasePowerSensor, view, point, mode)
    for phase in 1:3
        ee_stamp_short!(residual, jacobian, view, point, phase, phase + 3, phase)
    end
    return nothing
end

@inline function component_outputs!(y, ::ThreePhasePowerSensor, view, point, mode)
    voltage_a = across(point, view, 1)
    voltage_b = across(point, view, 2)
    voltage_c = across(point, view, 3)
    current_a = internal(point, view, 1)
    current_b = internal(point, view, 2)
    current_c = internal(point, view, 3)
    active_W = voltage_a * current_a + voltage_b * current_b + voltage_c * current_c
    reactive_var = ((voltage_b - voltage_c) * current_a + (voltage_c - voltage_a) * current_b +
        (voltage_a - voltage_b) * current_c) / sqrt(3)
    y[view.outputs[1]] = active_W
    y[view.outputs[2]] = reactive_var
    return nothing
end
