# 작업 503g: 압력 보상 펌프 (Pressure-Compensated Pump (IL)).
# 식은 Simscape 블록에 압력·각속도를 강제한 탐침 기록 (benchmarks/data/simscape_lib_fluid_systems_pressure_compensated_pump_probe_*.csv)으로 맞췄다.

"""
    PressureCompensatedPumpIL(; maximum_displacement_m3_rad=30e-6/(2π), minimum_displacement_m3_rad=0.1e-6/(2π),
        set_pressure_Pa=10e6, pressure_range_Pa=0.6e6, smoothing_factor=0.01, loss_model=:analytical,
        nominal_displacement_m3_rad=30e-6/(2π), 그 밖의 손실 매개변수는 `VariableDisplacementPumpIL`과 같다)

압력 보상 펌프다. 포트는 (A, B, R, C, X, Y)이고 X, Y는 제어 압력을 재는 포트다 (유량 없음).
l = (p_X − p_Y − p_set)/p_range를 [0, 1]로 자르고 매끈 함수 σ (`pump_smooth_fraction`)를 지나
용량 D = D_max − (D_max − D_min) σ(l)를 정한다. 유량과 토크는 `VariableDisplacementPumpIL`과 같고 용량 문턱은 D_min/2다.
손실 방식은 :analytical, :tabulated_efficiency, :tabulated_loss를 받는다 (입력 방식과 용량 동특성은 아직 없다).
검사: D_max > D_min > 0, p_range > 0, 0 ≤ f ≤ 1.
"""
struct PressureCompensatedPumpIL <: Component
    machine::VariableDisplacementMachineIL{true}
    maximum_displacement_m3_rad::Float64
    minimum_displacement_m3_rad::Float64
    set_pressure_Pa::Float64
    pressure_range_Pa::Float64
    smoothing_factor::Float64
end

function PressureCompensatedPumpIL(; maximum_displacement_m3_rad=30e-6 / (2π), minimum_displacement_m3_rad=0.1e-6 / (2π),
        set_pressure_Pa=10e6, pressure_range_Pa=0.6e6, smoothing_factor=0.01, loss_model=:analytical,
        nominal_displacement_m3_rad=30e-6 / (2π), loss_keywords...)
    maximum_displacement_m3_rad = positive_liquid_parameter(maximum_displacement_m3_rad, :maximum_displacement_m3_rad)
    minimum_displacement_m3_rad = positive_liquid_parameter(minimum_displacement_m3_rad, :minimum_displacement_m3_rad)
    set_pressure_Pa = liquid_parameter(set_pressure_Pa, :set_pressure_Pa)
    pressure_range_Pa = positive_liquid_parameter(pressure_range_Pa, :pressure_range_Pa)
    smoothing_factor = liquid_parameter(smoothing_factor, :smoothing_factor)
    if minimum_displacement_m3_rad >= maximum_displacement_m3_rad
        throw(ArgumentError("minimum_displacement_m3_rad must be less than maximum_displacement_m3_rad"))
    end
    if smoothing_factor < 0
        throw(ArgumentError("smoothing_factor must not be negative"))
    end
    if smoothing_factor > 1
        throw(ArgumentError("smoothing_factor must not exceed 1"))
    end
    model = liquid_choice(loss_model, :loss_model, (:analytical, :tabulated_efficiency, :tabulated_loss))
    machine = VariableDisplacementPumpIL(; nominal_displacement_m3_rad,
        displacement_threshold_m3_rad=minimum_displacement_m3_rad / 2, loss_model=model, loss_keywords...)
    return PressureCompensatedPumpIL(machine, maximum_displacement_m3_rad, minimum_displacement_m3_rad, set_pressure_Pa,
        pressure_range_Pa, smoothing_factor)
end

function with_domain_parameters(component::PressureCompensatedPumpIL, port_parameters)
    machine = with_domain_parameters(component.machine, port_parameters)
    return PressureCompensatedPumpIL(machine, component.maximum_displacement_m3_rad,
        component.minimum_displacement_m3_rad, component.set_pressure_Pa, component.pressure_range_Pa,
        component.smoothing_factor)
end

port_domains(::PressureCompensatedPumpIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalRotational,
    MechanicalRotational, IsothermalLiquid, IsothermalLiquid)
is_linear(::PressureCompensatedPumpIL) = false

"""
    pressure_compensated_displacement(component, control_pressure_Pa)

제어 압력 p_X − p_Y [Pa]에서 용량 D [m³/rad]를 반환한다 (이중수도 받는다).
"""
function pressure_compensated_displacement(component::PressureCompensatedPumpIL, control_pressure_Pa)
    fraction = (control_pressure_Pa - component.set_pressure_Pa) / component.pressure_range_Pa
    if dual_value(fraction) <= 0
        fraction = zero(fraction)
    elseif dual_value(fraction) >= 1
        fraction = zero(fraction) + 1
    end
    smooth = pump_smooth_fraction(fraction, component.smoothing_factor)
    span = component.maximum_displacement_m3_rad - component.minimum_displacement_m3_rad
    return component.maximum_displacement_m3_rad - span * smooth
end

"""
    pressure_compensated_flows(component, density, pressure_difference, speed, control_pressure)

질량 유량 ṁ (A에서 B로) [kg/s]와 축 토크 τ [N·m]를 반환한다. Δp = p_B − p_A.
"""
function pressure_compensated_flows(component::PressureCompensatedPumpIL, density, pressure_difference, speed,
        control_pressure)
    displacement = pressure_compensated_displacement(component, control_pressure)
    return variable_displacement_flows(component.machine, true, density, pressure_difference, speed, displacement,
        0.0, 0.0)
end

@inline function evaluate!(residual, jacobian, component::PressureCompensatedPumpIL, view, point, mode)
    fluid = component.machine.fluid
    pressure_a, pressure_b, speed_r, speed_c, pressure_x, pressure_y = seed_duals((across(point, view, 1),
        across(point, view, 2), across(point, view, 3), across(point, view, 4), across(point, view, 5),
        across(point, view, 6)))
    density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    mass_flow, torque = pressure_compensated_flows(component, density, pressure_b - pressure_a, speed_r - speed_c,
        pressure_x - pressure_y)
    flows = (mass_flow, -mass_flow, torque, -torque)
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), port_node(view, 5),
        port_node(view, 6))
    for k in 1:4
        row = nodes[k]
        if row == 0
            continue
        end
        residual[row] += flows[k].value
        for n in 1:6
            add_jacobian!(jacobian, row, nodes[n], flows[k].partials[n])
        end
    end
    return nothing
end
