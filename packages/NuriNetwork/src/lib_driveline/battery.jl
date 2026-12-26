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
(β = (1 − V₀ SOC₁ / V₁) / (1 − SOC₁)). 자가 방전은 아직 없다. 열 포트가 있는 것은 `ThermalBattery`다.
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

"""
    HeatedBattery(battery)

내부 저항의 열 Q = R₁ i² [W]를 열 마디 H로 보내는 `SystemLevelBattery`다. 포트는 (+, −, H)다.
"""
struct HeatedBattery <: Component
    battery::SystemLevelBattery
end

port_domains(::HeatedBattery) = (Electrical, Electrical, Thermal)
component_internals(::HeatedBattery) = 1
component_states(component::HeatedBattery) = component_states(component.battery)
initial_states(component::HeatedBattery) = initial_states(component.battery)
is_linear(::HeatedBattery) = false

@inline function evaluate!(residual, jacobian, component::HeatedBattery, view, point, mode)
    evaluate!(residual, jacobian, component.battery, view, point, mode)
    current_A = internal(point, view, 1)
    resistance_Ohm = component.battery.internal_resistance_Ohm
    # H 포트에서 부품으로 들어오는 열 흐름은 발생 열의 음수다.
    add_flow!(residual, view, 3, -resistance_Ohm * current_A^2)
    add_jacobian!(jacobian, port_node(view, 3), view.internals[1], -2 * resistance_Ohm * current_A)
    return nothing
end

@inline state_derivatives!(dx, component::HeatedBattery, view, point, mode) =
    state_derivatives!(dx, component.battery, view, point, mode)

"""
    ThermalBattery(battery; heat_capacity_J_K=30e3, initial_temperature_K=300)

열 포트를 켠 Battery (System-Level)다. 내부 저항의 열이 전지의 열용량 C [J/K]를 데운다. 포트는 (+, −, H)다.
"""
struct ThermalBattery <: CompositeComponent
    cell::HeatedBattery
    body::ThermalMass

    function ThermalBattery(battery::SystemLevelBattery; heat_capacity_J_K=30e3, initial_temperature_K=300)
        body = ThermalMass(; mass_kg=heat_capacity_J_K, specific_heat_J_kg_K=1, initial_temperature_K)
        return new(HeatedBattery(battery), body)
    end
end

composite_parts(assembly::ThermalBattery) = [("cell", assembly.cell, (1, 2, 3)), ("body", assembly.body, (3,))]
composite_port_domains(::ThermalBattery) = (Electrical, Electrical, Thermal)

"케이스의 선택값에 따라 `SystemLevelBattery`나 열 포트가 있는 `ThermalBattery`를 만든다."
function system_level_battery_from_case(; thermal_port=:omit, heat_capacity_J_K=30e3, initial_temperature_K=300, keywords...)
    if thermal_port ∉ (:omit, :model)
        throw(ArgumentError("thermal_port must be omit or model"))
    end
    battery = SystemLevelBattery(; keywords...)
    return thermal_port === :model ? ThermalBattery(battery; heat_capacity_J_K, initial_temperature_K) : battery
end
