# 503o 제어 차압 X−Y가 용량을 바꾼다. 유량과 축 토크의 부호는 기존 가변 용량 펌프와 같다.
"""
    PressureCompensatedPumpIL(; maximum_displacement_m3_rad=30e-6/(2π),
        minimum_displacement_m3_rad=0.1e-6/(2π), setting_pressure_Pa=1e7,
        regulation_range_Pa=6e5, smoothing_factor=0.01, displacement_dynamics=false, ...)

포트 순서는 (A, B, R, C, X, Y)다. 제어 압력 X−Y [Pa]가 증가할수록 용량 [m³/rad]이 감소한다.
X와 Y에는 질량 유량이 없다. 지연을 켜면 제어 차압을 시정수 τ [s]로 1차 필터링한 뒤
용량을 계산한다. 초기 필터 압력은 initial_control_pressure_Pa [Pa]로 정한다.
"""
struct PressureCompensatedPumpIL <: Component
    nominal::FixedDisplacementMachineIL{true}
    maximum_displacement_m3_rad::Float64
    minimum_displacement_m3_rad::Float64
    setting_pressure_Pa::Float64
    regulation_range_Pa::Float64
    smoothing_factor::Float64
    displacement_dynamics::Bool
    time_constant_s::Float64
    initial_control_pressure_Pa::Float64
end

function PressureCompensatedPumpIL(; maximum_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        minimum_displacement_m3_rad=0.1e-6 / (2π), setting_pressure_Pa=1e7, regulation_range_Pa=6e5,
        smoothing_factor=0.01, displacement_dynamics=false, time_constant_s=0.1, initial_control_pressure_Pa=0,
        nominal_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=1e7, volumetric_efficiency=0.92,
        mechanical_efficiency=0.88, no_load_torque_N_m=0)
    machine = VariableDisplacementPumpIL(; nominal_displacement_m3_rad, nominal_speed_rad_s,
        nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m)
    maximum = positive_liquid_parameter(maximum_displacement_m3_rad, :maximum_displacement_m3_rad)
    minimum = positive_liquid_parameter(minimum_displacement_m3_rad, :minimum_displacement_m3_rad)
    if minimum >= maximum
        throw(ArgumentError("minimum_displacement_m3_rad must be smaller than maximum_displacement_m3_rad"))
    end
    setting = positive_liquid_parameter(setting_pressure_Pa, :setting_pressure_Pa)
    band = positive_liquid_parameter(regulation_range_Pa, :regulation_range_Pa)
    if !isfinite(setting + band) || setting + band <= setting
        throw(ArgumentError("regulation range must have a distinct finite upper bound"))
    end
    smoothing = liquid_parameter(smoothing_factor, :smoothing_factor)
    if smoothing < 0 || smoothing > 1
        throw(ArgumentError("smoothing_factor must be in [0, 1]"))
    end
    if !isa(displacement_dynamics, Bool)
        throw(ArgumentError("displacement_dynamics must be a Boolean"))
    end
    tau = positive_liquid_parameter(time_constant_s, :time_constant_s)
    initial = liquid_parameter(initial_control_pressure_Pa, :initial_control_pressure_Pa)
    return PressureCompensatedPumpIL(machine.nominal, maximum, minimum, setting, band, smoothing,
        displacement_dynamics, tau, initial)
end

port_domains(c::PressureCompensatedPumpIL) = (port_domains(c.nominal)..., IsothermalLiquid, IsothermalLiquid)
is_linear(::PressureCompensatedPumpIL) = false
component_states(c::PressureCompensatedPumpIL) = c.displacement_dynamics ? 1 : 0
initial_states(c::PressureCompensatedPumpIL) = c.displacement_dynamics ? [c.initial_control_pressure_Pa] : Float64[]

function with_domain_parameters(c::PressureCompensatedPumpIL, ports)
    return PressureCompensatedPumpIL(with_domain_parameters(c.nominal, ports), c.maximum_displacement_m3_rad,
        c.minimum_displacement_m3_rad, c.setting_pressure_Pa, c.regulation_range_Pa, c.smoothing_factor,
        c.displacement_dynamics, c.time_constant_s, c.initial_control_pressure_Pa)
end

# 양쪽 끝의 폭 w에서 기울기 0과 중앙 직선의 기울기가 이어지는 이차식이다.
@inline function compensated_displacement_il(c, control)
    x = (control - c.setting_pressure_Pa) / c.regulation_range_Pa
    w = c.smoothing_factor / 2
    if dual_value(x) <= 0
        return zero(x) + c.maximum_displacement_m3_rad
    elseif dual_value(x) >= 1
        return zero(x) + c.minimum_displacement_m3_rad
    elseif dual_value(x) < w
        fraction = x^2 / (2 * w * (1 - w))
    elseif dual_value(x) > 1 - w
        fraction = 1 - (1 - x)^2 / (2 * w * (1 - w))
    else
        fraction = (x - w / 2) / (1 - w)
    end
    return c.maximum_displacement_m3_rad - (c.maximum_displacement_m3_rad - c.minimum_displacement_m3_rad) * fraction
end

@inline function evaluate!(residual, jacobian, c::PressureCompensatedPumpIL, view, point, mode)
    pa, pb, wr, wc, px, py = seed_duals(ntuple(i -> across(point, view, i), 6))
    control = c.displacement_dynamics ? state(point, view, 1) + zero(px) : px - py
    displacement = compensated_displacement_il(c, control)
    nominal = c.nominal
    density = (liquid_density_dual(nominal.fluid, pa) + liquid_density_dual(nominal.fluid, pb)) / 2
    flow, torque = displacement_machine_flows(nominal.losses, true, displacement, density, pb - pa,
        wr - wc, 0.0, 0.0, displacement / nominal.displacement_m3_rad)
    flows = (flow, -flow, torque, -torque)
    for i in 1:4
        add_flow!(residual, view, i, flows[i].value)
        for j in 1:6
            slope = jacobian isa JacobianPatternRecorder ? 1.0 : flows[i].partials[j]
            add_jacobian!(jacobian, port_node(view, i), port_node(view, j), slope)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, c::PressureCompensatedPumpIL, view, point, mode)
    if c.displacement_dynamics
        control = across(point, view, 5) - across(point, view, 6)
        dx[view.states[1]] = (control - state(point, view, 1)) / c.time_constant_s
    end
    return nothing
end

register_network_component!("pressure_compensated_pump_il", PressureCompensatedPumpIL,
    merge(VARIABLE_IL_MACHINE_KEYS, (displacement_max=:maximum_displacement_m3_rad,
        displacement_min=:minimum_displacement_m3_rad, p_set_differential=:setting_pressure_Pa,
        p_range=:regulation_range_Pa, smoothing_factor=:smoothing_factor,
        displacement_dynamics=:displacement_dynamics, tau=:time_constant_s, p_control=:initial_control_pressure_Pa)))
