# Driveline Battery (System-Level): 내부 저항이 있는 전압원, 선택 유한 용량.
# 식은 MathWorks 공개 문서와 PC의 매개변수 표 (`.sscp`라 원본 식은 못 읽음)를 따른다.

"""
    SystemLevelBattery(; nominal_voltage_V=12, internal_resistance_Ohm=2, capacity=:infinite,
                       rated_capacity_Ah=50, measured_voltage_V=11.5, measured_charge_Ah=25,
                       initial_charge_Ah=50)

Simscape Driveline Battery (System-Level). 포트 (+, −). 내부 미지수 i는 +에서 −로 전지를 지나는
충전 전류 [A]다.

    v₊ − v₋ = V(q) + R₁ i

`:infinite`면 V = V₀이다. `:finite`면 전하 q [A·s]가 상태이고 dq/dt = i,
SOC = q / Q, V = V₀ SOC / (1 − β (1 − SOC))이며 β는 q = AH₁에서 V = V₁이 되게 정한다
(β = (1 − V₀ SOC₁ / V₁) / (1 − SOC₁)). 자가 방전과 열 포트는 아직 없다.
"""
struct SystemLevelBattery <: Component
    nominal_voltage_V::Float64
    internal_resistance_Ohm::Float64
    finite::Bool
    capacity_C::Float64
    shape_factor::Float64
    initial_charge_C::Float64

    function SystemLevelBattery(; nominal_voltage_V=12, internal_resistance_Ohm=2, capacity=:infinite,
                                rated_capacity_Ah=50, measured_voltage_V=11.5, measured_charge_Ah=25,
                                initial_charge_Ah=50)
        nominal_voltage_V = checked_positive_parameter(nominal_voltage_V, :nominal_voltage_V)
        internal_resistance_Ohm = checked_nonnegative_parameter(internal_resistance_Ohm, :internal_resistance_Ohm)
        if capacity !== :infinite && capacity !== :finite
            throw(ArgumentError("capacity must be :infinite or :finite"))
        end
        rated_capacity_Ah = checked_positive_parameter(rated_capacity_Ah, :rated_capacity_Ah)
        measured_voltage_V = checked_positive_parameter(measured_voltage_V, :measured_voltage_V)
        measured_charge_Ah = checked_positive_parameter(measured_charge_Ah, :measured_charge_Ah)
        if measured_charge_Ah >= rated_capacity_Ah || measured_voltage_V >= nominal_voltage_V
            throw(ArgumentError("measured point must be below the rated capacity and nominal voltage"))
        end
        initial_charge_Ah = checked_nonnegative_parameter(initial_charge_Ah, :initial_charge_Ah)
        measured_soc = measured_charge_Ah / rated_capacity_Ah
        shape_factor = (1 - nominal_voltage_V * measured_soc / measured_voltage_V) / (1 - measured_soc)
        return new(nominal_voltage_V, internal_resistance_Ohm, capacity === :finite, 3600 * rated_capacity_Ah,
            shape_factor, 3600 * initial_charge_Ah)
    end
end

port_domains(::SystemLevelBattery) = (Electrical, Electrical)
component_internals(::SystemLevelBattery) = 1
component_states(battery::SystemLevelBattery) = battery.finite ? 1 : 0
initial_states(battery::SystemLevelBattery) = battery.finite ? [battery.initial_charge_C] : Float64[]

"""
    battery_voltage(battery, charge_C)

전하 q [A·s]에서 개방 전압 V [V]를 반환한다 (무한 용량이면 V₀).
"""
@inline function battery_voltage(battery::SystemLevelBattery, charge_C)
    if battery.finite
        soc = charge_C / battery.capacity_C
        return battery.nominal_voltage_V * soc / (1 - battery.shape_factor * (1 - soc))
    end
    return battery.nominal_voltage_V
end

@inline function evaluate!(residual, jacobian, battery::SystemLevelBattery, view, point, mode)
    current_A = internal(point, view, 1)
    open_circuit_V = battery.finite ? battery_voltage(battery, state(point, view, 1)) : battery.nominal_voltage_V
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    resistance = battery.internal_resistance_Ohm
    add_equation!(residual, view, 1, across_difference(point, view) - open_circuit_V - resistance * current_A)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -resistance)
    return nothing
end

@inline function state_derivatives!(dx, battery::SystemLevelBattery, view, point, mode)
    if battery.finite
        dx[view.states[1]] = internal(point, view, 1)
    end
    return nothing
end
