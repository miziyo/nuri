# 물리 신호가 정하는 효율로 단순 기어의 맞물림 손실을 계산한다.

"""
    SimpleGearVariableEfficiency(; ratio=2, output_direction=:opposite,
        minimum_efficiency=0.01, power_threshold_W=0.001, base_viscous_N_m_s_rad=0,
        follower_viscous_N_m_s_rad=0, thermal_port=false)

B와 F의 각속도 [rad/s]는 `ω_B = s g ω_F`를 만족한다. 기어비 g는 무차원이며
`:opposite`이면 s = −1, `:same`이면 s = +1이다. 효율 입력 E와 η_min은 무차원이다.
맞물림 토크 t_B, λ [N·m]에 대해 `t_B c(x) − λ = 0`을 푼다.
`x = 4t_B ω_B/p_th`, `c(x) = η(1+tanh(x))/2 + (1−tanh(x))/(2η)`이며,
p_th는 동력 문턱 [W], η는 입력 E를 [η_min, 1]로 자른 값이다.
각 축에는 점성 토크 μω [N·m]를 더한다. 열 포트 H를 쓰면
`Q = (t_B − λ)ω_B + μ_B ω_B² + μ_F ω_F²` [W]를 내보낸다.
"""
struct SimpleGearVariableEfficiency <: LossGear
    signed_ratio::Float64
    minimum_efficiency::Float64
    power_threshold_W::Float64
    base_viscous_N_m_s_rad::Float64
    follower_viscous_N_m_s_rad::Float64
    thermal_port::Bool

    function SimpleGearVariableEfficiency(; ratio=2, output_direction=:opposite, minimum_efficiency=0.01,
            power_threshold_W=0.001, base_viscous_N_m_s_rad=0, follower_viscous_N_m_s_rad=0, thermal_port=false)
        checked_ratio = positive_planetary_parameter(ratio, "ratio [1]")
        if output_direction !== :opposite && output_direction !== :same
            throw(ArgumentError("rotation_direction must be opposite or same"))
        end
        checked_efficiency = mechanism_parameter(minimum_efficiency, "minimum_efficiency")
        if checked_efficiency <= 0 || checked_efficiency >= 1
            throw(ArgumentError("minimum_efficiency must be between 0 and 1 (exclusive)"))
        end
        threshold_W = positive_planetary_parameter(power_threshold_W, "power_threshold_W")
        base_viscous = gear_viscous(base_viscous_N_m_s_rad, "mu_visc B [N·m·s/rad]")
        follower_viscous = gear_viscous(follower_viscous_N_m_s_rad, "mu_visc F [N·m·s/rad]")
        check_gear_flag(thermal_port, "thermal_port")
        signed_ratio = output_direction === :opposite ? -checked_ratio : checked_ratio
        return new(signed_ratio, checked_efficiency, threshold_W, base_viscous, follower_viscous, thermal_port)
    end
end

gear_has_heat(gear::SimpleGearVariableEfficiency) = gear.thermal_port
port_domains(gear::SimpleGearVariableEfficiency) = gear_port_domains(gear, (MechanicalRotational, MechanicalRotational))
component_internals(::SimpleGearVariableEfficiency) = 2
component_inputs(::SimpleGearVariableEfficiency) = 1
is_linear(::SimpleGearVariableEfficiency) = false
component_guards(::SimpleGearVariableEfficiency) = 2
initial_mode(::SimpleGearVariableEfficiency) = 1

"""
    guards!(guards, gear::SimpleGearVariableEfficiency, view, point, mode)

효율 입력 E의 자름 조건 `E − η_min`, `E − 1`을 차례로 쓴다.
"""
function guards!(guards, gear::SimpleGearVariableEfficiency, view, point, mode)
    efficiency_input = input(point, view, 1)
    guards[view.guards[1]] = efficiency_input - gear.minimum_efficiency
    guards[view.guards[2]] = efficiency_input - 1.0
    return nothing
end

function next_mode(::SimpleGearVariableEfficiency, mode, guard)
    if guard == 1
        return adjacent_gear_interval(mode, 1)
    elseif guard == 2
        return adjacent_gear_interval(mode, 2)
    end
    return mode
end

function settled_mode(gear::SimpleGearVariableEfficiency, view, point, mode)
    efficiency_input = input(point, view, 1)
    if efficiency_input < gear.minimum_efficiency
        return 0
    elseif efficiency_input > 1
        return 2
    elseif gear.minimum_efficiency < efficiency_input < 1
        return 1
    end
    return mode
end

"""
    evaluate!(residual, jacobian, gear::SimpleGearVariableEfficiency, view, point, mode)

`ω_B − s g ω_F = 0`, `t_B c(x) − λ = 0`과 두 식의 편미분을 조립한다.
`c(x) = η(1+tanh(x))/2 + (1−tanh(x))/(2η)`, `x = 4t_B ω_B/p_th`이며
효율 η는 모드별로 η_min, E, 1이다.
"""
function evaluate!(residual, jacobian, gear::SimpleGearVariableEfficiency, view, point, mode)
    base_torque_N_m = internal(point, view, 1)
    multiplier_N_m = internal(point, view, 2)
    stamp_variable_gear_ports!(residual, jacobian, gear, view, point, base_torque_N_m, multiplier_N_m)

    # 사건의 위치를 찾는 동안에도 가운데 모드에서는 입력 E를 그대로 쓴다.
    if mode == 0
        efficiency = gear.minimum_efficiency
    elseif mode == 2
        efficiency = 1.0
    else
        efficiency = input(point, view, 1)
    end
    base_speed_rad_s = across(point, view, 1)
    x = 4 * base_torque_N_m * base_speed_rad_s / gear.power_threshold_W
    transition = tanh(x)
    inverse_efficiency = 1 / efficiency
    factor = efficiency * (1 + transition) / 2 + inverse_efficiency * (1 - transition) / 2
    slope_x = (efficiency - inverse_efficiency) / 2 * (1 - transition^2)

    # t_B와 ω_B가 모두 x에 들어가므로 두 열에 연쇄 법칙을 적용한다.
    row = view.internals[2]
    torque_derivative = factor + base_torque_N_m * slope_x * 4 * base_speed_rad_s / gear.power_threshold_W
    speed_derivative = base_torque_N_m * slope_x * 4 * base_torque_N_m / gear.power_threshold_W
    add_equation!(residual, view, 2, base_torque_N_m * factor - multiplier_N_m)
    add_jacobian!(jacobian, row, view.internals[1], torque_derivative)
    add_jacobian!(jacobian, row, row, -1.0)
    add_jacobian!(jacobian, row, port_node(view, 1), speed_derivative)
    return nothing
end
