# 사판의 액추에이터 A와 피스톤 P는 직선, 구동축 S는 회전 포트다.
struct SwashPlateMechanism{Legacy} <: Component
    actuator_arm_m::Float64
    pitch_radius_m::Float64
    piston_offset_m::Float64
    viscous_friction_N_s_m::Float64
    initial_angle_rad::Float64
    initial_displacement_m::Float64
end

function SwashPlateMechanism{L}(; actuator_arm_m=0.065, pitch_radius_m=0.05, piston_offset_m=0,
        viscous_friction_N_s_m=50, initial_angle_rad=0, initial_displacement_m=0) where {L}
    arm = positive_liquid_parameter(actuator_arm_m, :actuator_arm_m)
    radius = positive_liquid_parameter(pitch_radius_m, :pitch_radius_m)
    offset = liquid_parameter(piston_offset_m, :piston_offset_m)
    friction = liquid_parameter(viscous_friction_N_s_m, :viscous_friction_N_s_m)
    angle = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
    displacement = finite_mechanical_parameter(initial_displacement_m, :initial_displacement_m)
    if offset < 0 || friction < 0
        throw(ArgumentError("piston_offset_m and viscous_friction_N_s_m must be nonnegative"))
    end
    return SwashPlateMechanism{L}(arm, radius, offset, friction, angle, displacement)
end

"""
    SwashPlate(; actuator_arm_m=0.065, pitch_radius_m=0.05, piston_offset_m=0, ...)

사판. 액추에이터의 이동과 축 회전을 피스톤 속도로 변환하고 반력을 A와 S로 되돌린다.
상태는 축 각도 [rad]와 액추에이터 변위 [m]다. 점성 손실만큼 기계 동력을 소모한다.
"""
const SwashPlate = SwashPlateMechanism{false}

"""
    SwashPlateH(; actuator_arm_m=0.065, pitch_radius_m=0.05, piston_offset_m=0, ...)

구형 유압 라이브러리의 사판 호환 모델. R2026a에서 피스톤 오프셋에 따른 액추에이터
반력 항의 부호가 SwashPlate와 반대다. 오프셋이 있으면 동력 수지에 차이가 생긴다.
"""
const SwashPlateH = SwashPlateMechanism{true}

port_domains(::SwashPlateMechanism) = (MechanicalTranslational, MechanicalTranslational, MechanicalRotational)
component_states(::SwashPlateMechanism) = 2
component_internals(::SwashPlateMechanism) = 1
initial_states(c::SwashPlateMechanism) = [c.initial_angle_rad, c.initial_displacement_m]
is_linear(::SwashPlateMechanism) = false

@inline function state_derivatives!(dx, ::SwashPlateMechanism, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    dx[view.states[2]] = across(point, view, 1)
    return nothing
end

@inline function evaluate!(residual, jacobian, c::SwashPlateMechanism{L}, view, point, mode) where {L}
    angle = state(point, view, 1)
    displacement = state(point, view, 2)
    va = across(point, view, 1)
    vp = across(point, view, 2)
    omega = across(point, view, 3)
    force = internal(point, view, 1)
    arm = c.actuator_arm_m
    ratio = c.pitch_radius_m / arm
    sine, cosine = sincos(angle)
    offset = (c.piston_offset_m / arm) * (displacement / hypot(arm, displacement))
    # vp = dxp/dxa · va + dxp/dγ · ω. 회전과 직선 운동에 같은 기구학을 적용한다.
    projection = ratio * cosine
    lever = ratio * displacement * sine
    gain = projection + offset
    reaction = L ? projection - offset : gain
    drag = c.viscous_friction_N_s_m * c.pitch_radius_m^2
    add_flow!(residual, view, 1, reaction * force)
    add_flow!(residual, view, 2, force)
    add_flow!(residual, view, 3, drag * omega - lever * force)
    add_equation!(residual, view, 1, vp + gain * va - lever * omega)
    a = port_node(view, 1)
    p = port_node(view, 2)
    s = port_node(view, 3)
    row = view.internals[1]
    add_jacobian!(jacobian, a, row, reaction)
    add_jacobian!(jacobian, p, row, 1.0)
    add_jacobian!(jacobian, s, row, -lever)
    add_jacobian!(jacobian, s, s, drag)
    add_jacobian!(jacobian, row, a, gain)
    add_jacobian!(jacobian, row, p, 1.0)
    add_jacobian!(jacobian, row, s, -lever)
    return nothing
end

"""
    AngleSensorH(; phase_angle_rad=0)

구형 유압 기계용 각도 센서. 한 축의 각속도를 적분하며 토크를 가하지 않는다.
위상각을 포함한 회전각을 0 이상 2π 미만의 라디안으로 출력한다.
"""
struct AngleSensorH <: Component
    phase_angle_rad::Float64
    function AngleSensorH(; phase_angle_rad=0)
        return new(finite_mechanical_parameter(phase_angle_rad, :phase_angle_rad))
    end
end

port_domains(::AngleSensorH) = (MechanicalRotational,)
component_states(::AngleSensorH) = 1
initial_states(c::AngleSensorH) = [c.phase_angle_rad]
component_outputs(::AngleSensorH) = 1
evaluate!(residual, jacobian, ::AngleSensorH, view, point, mode) = nothing

@inline function state_derivatives!(dx, ::AngleSensorH, view, point, mode)
    dx[view.states[1]] = across(point, view, 1)
    return nothing
end

@inline function component_outputs!(y, ::AngleSensorH, view, point, mode)
    y[view.outputs[1]] = mod(state(point, view, 1), 2π)
    return nothing
end

register_network_component!("swash_plate", SwashPlate,
    (actuator_arm=:actuator_arm_m, pitch_radius=:pitch_radius_m, h_offset=:piston_offset_m,
        mu_visc=:viscous_friction_N_s_m, rotor_angle=:initial_angle_rad, actuator_displacement=:initial_displacement_m))
register_network_component!("swash_plate_h", SwashPlateH,
    (act_arm=:actuator_arm_m, pitch_rad=:pitch_radius_m, h_off=:piston_offset_m,
        mu_visc=:viscous_friction_N_s_m, phase_angle=:initial_angle_rad, act_init_disp=:initial_displacement_m))
register_network_component!("angle_sensor_h", AngleSensorH, (phase_angle=:phase_angle_rad,))
