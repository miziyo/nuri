# 작업 503f: 액셜 피스톤 기계의 보조 부품 Swash Plate (사판)와 Valve Plate Orifice (IL) (밸브판 오리피스).
# 식은 Simscape 블록에 운동·압력을 강제한 탐침 기록 (benchmarks/data/simscape_lib_fluid_systems_*_probe_*.csv)으로 맞췄다.

"""
    SwashPlate(; actuator_arm_m=0.065, pitch_radius_m=0.05, offset_m=0, viscous_friction_N_s_m=50,
        initial_rotor_angle_rad=0, initial_actuator_displacement_m=0)

사판. 포트 순서는 A (직선, 구동기), P (직선, 피스톤), S (회전, 축)다. 상태는 회전자 각 θ [rad]와 구동기 변위 x [m]이고
θ̇ = ω_S, ẋ = v_A다. L_a 구동기 팔, r 피치 반지름, h 오프셋, μ 점성 계수일 때
c = h (x/L_a)/√(1 + (x/L_a)²)/L_a, a = −(r/L_a) cos θ − c, b = (r/L_a) x sin θ이고
피스톤 속도는 v_P = a v_A + b ω다. 들어오는 힘과 토크는 F_A = −a F_P, τ_S = −b F_P + μ r² ω다
(F_P는 내부 미지수). 판 각도는 atan(|x|/L_a)다. 검사: L_a, r > 0, h, μ ≥ 0.
"""
struct SwashPlate <: Component
    actuator_arm_m::Float64
    pitch_radius_m::Float64
    offset_m::Float64
    viscous_friction_N_s_m::Float64
    initial_rotor_angle_rad::Float64
    initial_actuator_displacement_m::Float64
end

function SwashPlate(; actuator_arm_m=0.065, pitch_radius_m=0.05, offset_m=0, viscous_friction_N_s_m=50,
        initial_rotor_angle_rad=0, initial_actuator_displacement_m=0)
    actuator_arm_m = mechanism_parameter(actuator_arm_m, "actuator_arm_m")
    pitch_radius_m = mechanism_parameter(pitch_radius_m, "pitch_radius_m")
    offset_m = mechanism_parameter(offset_m, "offset_m")
    viscous_friction_N_s_m = mechanism_parameter(viscous_friction_N_s_m, "viscous_friction_N_s_m")
    initial_rotor_angle_rad = mechanism_parameter(initial_rotor_angle_rad, "initial_rotor_angle_rad")
    initial_actuator_displacement_m = mechanism_parameter(initial_actuator_displacement_m,
        "initial_actuator_displacement_m")
    if actuator_arm_m <= 0
        throw(ArgumentError("actuator_arm_m must be positive"))
    end
    if pitch_radius_m <= 0
        throw(ArgumentError("pitch_radius_m must be positive"))
    end
    if offset_m < 0
        throw(ArgumentError("offset_m must not be negative"))
    end
    if viscous_friction_N_s_m < 0
        throw(ArgumentError("viscous_friction_N_s_m must not be negative"))
    end
    return SwashPlate(actuator_arm_m, pitch_radius_m, offset_m, viscous_friction_N_s_m, initial_rotor_angle_rad,
        initial_actuator_displacement_m)
end

port_domains(::SwashPlate) = (MechanicalTranslational, MechanicalTranslational, MechanicalRotational)
component_states(::SwashPlate) = 2
component_internals(::SwashPlate) = 1
has_state_dependent_coefficients(::SwashPlate) = true
is_linear(::SwashPlate) = false
initial_states(plate::SwashPlate) = [plate.initial_rotor_angle_rad, plate.initial_actuator_displacement_m]

"""
    swash_plate_kinematics(plate, rotor_angle_rad, displacement_m)

피스톤 속도 계수 (a, b)를 반환한다: v_P = a v_A + b ω.
"""
function swash_plate_kinematics(plate::SwashPlate, rotor_angle_rad, displacement_m)
    arm_m = plate.actuator_arm_m
    ratio = plate.pitch_radius_m / arm_m
    slope = displacement_m / arm_m
    offset_term = plate.offset_m * slope / sqrt(1 + slope^2) / arm_m
    actuator_factor = -ratio * cos(rotor_angle_rad) - offset_term
    speed_factor = ratio * displacement_m * sin(rotor_angle_rad)
    return actuator_factor, speed_factor
end

"""
    swash_plate_angle(plate, displacement_m)

판 각도 atan(|x|/L_a) [rad].
"""
swash_plate_angle(plate::SwashPlate, displacement_m) = atan(abs(displacement_m) / plate.actuator_arm_m)

"""
    swash_plate_loads(plate, rotor_angle_rad, displacement_m, angular_velocity_rad_s, piston_force_N)

들어오는 구동기 힘 F_A [N]와 축 토크 τ_S [N·m]를 반환한다.
"""
function swash_plate_loads(plate::SwashPlate, rotor_angle_rad, displacement_m, angular_velocity_rad_s, piston_force_N)
    actuator_factor, speed_factor = swash_plate_kinematics(plate, rotor_angle_rad, displacement_m)
    damping = plate.viscous_friction_N_s_m * plate.pitch_radius_m^2
    actuator_force_N = -actuator_factor * piston_force_N
    torque_N_m = -speed_factor * piston_force_N + damping * angular_velocity_rad_s
    return actuator_force_N, torque_N_m
end

function evaluate!(residual, jacobian, plate::SwashPlate, view, point, mode)
    row = view.internals[1]
    piston_force_N = internal(point, view, 1)
    actuator_factor, speed_factor = swash_plate_kinematics(plate, state(point, view, 1), state(point, view, 2))
    damping = plate.viscous_friction_N_s_m * plate.pitch_radius_m^2
    actuator_node = port_node(view, 1)
    piston_node = port_node(view, 2)
    shaft_node = port_node(view, 3)
    angular_velocity_rad_s = across(point, view, 3)

    add_flow!(residual, view, 1, -actuator_factor * piston_force_N)
    add_jacobian!(jacobian, actuator_node, row, -actuator_factor)
    add_flow!(residual, view, 2, piston_force_N)
    add_jacobian!(jacobian, piston_node, row, 1.0)
    add_flow!(residual, view, 3, -speed_factor * piston_force_N + damping * angular_velocity_rad_s)
    add_jacobian!(jacobian, shaft_node, row, -speed_factor)
    add_jacobian!(jacobian, shaft_node, shaft_node, damping)

    # 식: v_P − a v_A − b ω = 0.
    velocity_residual = across(point, view, 2) - actuator_factor * across(point, view, 1) -
        speed_factor * angular_velocity_rad_s
    add_equation!(residual, view, 1, velocity_residual)
    add_jacobian!(jacobian, row, piston_node, 1.0)
    add_jacobian!(jacobian, row, actuator_node, -actuator_factor)
    add_jacobian!(jacobian, row, shaft_node, -speed_factor)
    return nothing
end

function state_derivatives!(dx, plate::SwashPlate, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    dx[view.states[2]] = across(point, view, 1)
    return nothing
end

"""
    ValvePlateOrificeIL(; piston_pitch_radius_m=0.05, orifice_diameter_m=0.005, pressure_angle_rad=0.06,
        phase_angle_rad=0, leakage_area_m2=1e-10, discharge_coefficient=0.64, critical_reynolds=150,
        smoothing_factor=0.01)

밸브판 오리피스. 포트 순서는 A, B이고 입력은 회전각 G [rad]다.
α = mod(G + φ, 2π), W = 2 asin(d/(2R))일 때 열림 l_o = 1 − (θ_p + W/2 − α)/W, 닫힘 l_c = 1 − (α − (π − W))/W를
[0, 1]로 자르고 매끈 함수 σ를 지난다. z = 2R sin((1 − l)W/2)/d, g = (2/π)(acos z − z√(1 − z²)),
면적은 S = S_leak + (π d²/4) min(g_o, g_c)다. σ(l)는 c = 1 − f/2일 때 l < f/2에서 l²/(f c),
l > 1 − f/2에서 1 − (1 − l)²/(f c), 그 사이는 (l − f/4)/c다.
유량은 ṁ = C_d S √(2ρ̄) Δp/(Δp² + Δp_c²)^(1/4), Δp_c = π/(8S) ρ̄ (ν Re_c/C_d)², ρ̄ = (ρ_A + ρ_B)/2다.
검사: R, d, S_leak, C_d, Re_c > 0, d < 2R, 0 ≤ f ≤ 1 (f = 0이면 σ(l) = l).
"""
struct ValvePlateOrificeIL <: Component
    piston_pitch_radius_m::Float64
    orifice_diameter_m::Float64
    pressure_angle_rad::Float64
    phase_angle_rad::Float64
    leakage_area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    smoothing_factor::Float64
    fluid::IsothermalLiquidFluid
end

function ValvePlateOrificeIL(; piston_pitch_radius_m=0.05, orifice_diameter_m=0.005, pressure_angle_rad=0.06,
        phase_angle_rad=0, leakage_area_m2=1e-10, discharge_coefficient=0.64, critical_reynolds=150,
        smoothing_factor=0.01)
    piston_pitch_radius_m = positive_liquid_parameter(piston_pitch_radius_m, :piston_pitch_radius_m)
    orifice_diameter_m = positive_liquid_parameter(orifice_diameter_m, :orifice_diameter_m)
    pressure_angle_rad = liquid_parameter(pressure_angle_rad, :pressure_angle_rad)
    phase_angle_rad = liquid_parameter(phase_angle_rad, :phase_angle_rad)
    leakage_area_m2 = positive_liquid_parameter(leakage_area_m2, :leakage_area_m2)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    smoothing_factor = liquid_parameter(smoothing_factor, :smoothing_factor)
    if smoothing_factor < 0
        throw(ArgumentError("smoothing_factor must not be negative"))
    end
    if orifice_diameter_m >= 2 * piston_pitch_radius_m
        throw(ArgumentError("orifice_diameter_m must be less than twice piston_pitch_radius_m"))
    end
    if smoothing_factor > 1
        throw(ArgumentError("smoothing_factor must not exceed 1"))
    end
    return ValvePlateOrificeIL(piston_pitch_radius_m, orifice_diameter_m, pressure_angle_rad, phase_angle_rad,
        leakage_area_m2, discharge_coefficient, critical_reynolds, smoothing_factor, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::ValvePlateOrificeIL, port_parameters)
    return ValvePlateOrificeIL(component.piston_pitch_radius_m, component.orifice_diameter_m,
        component.pressure_angle_rad, component.phase_angle_rad, component.leakage_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.smoothing_factor, port_parameters[1])
end

port_domains(::ValvePlateOrificeIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::ValvePlateOrificeIL) = 1
is_linear(::ValvePlateOrificeIL) = false

"""
    pump_smooth_fraction(fraction, smoothing_factor)

[0, 1]의 비율에 Simscape 매끈 함수 σ를 적용한다 (양 끝 폭 f/2에서 2차 곡선).
"""
function pump_smooth_fraction(fraction, smoothing_factor)
    if smoothing_factor <= 0
        return fraction
    end
    scale = 1 - smoothing_factor / 2
    if fraction < smoothing_factor / 2
        return fraction^2 / (smoothing_factor * scale)
    end
    if fraction > 1 - smoothing_factor / 2
        return 1 - (1 - fraction)^2 / (smoothing_factor * scale)
    end
    return (fraction - smoothing_factor / 4) / scale
end

# 원 두 개가 겹친 비율: z는 중심 거리를 지름으로 나눈 값.
function valve_plate_overlap(component::ValvePlateOrificeIL, fraction, window_rad)
    distance = 2 * component.piston_pitch_radius_m * sin((1 - fraction) * window_rad / 2) / component.orifice_diameter_m
    distance = clamp(distance, 0.0, 1.0)
    return (2 / π) * (acos(distance) - distance * sqrt(1 - distance^2))
end

"""
    valve_plate_orifice_area(component, angle_rad)

회전각 [rad]에서 오리피스 면적 [m²]을 반환한다.
"""
function valve_plate_orifice_area(component::ValvePlateOrificeIL, angle_rad)
    angle = mod(angle_rad + component.phase_angle_rad, 2π)
    window_rad = 2 * asin(component.orifice_diameter_m / (2 * component.piston_pitch_radius_m))
    opening = 1 - (component.pressure_angle_rad + window_rad / 2 - angle) / window_rad
    closing = 1 - (angle - (π - window_rad)) / window_rad
    opening = pump_smooth_fraction(clamp(opening, 0.0, 1.0), component.smoothing_factor)
    closing = pump_smooth_fraction(clamp(closing, 0.0, 1.0), component.smoothing_factor)
    overlap = min(valve_plate_overlap(component, opening, window_rad), valve_plate_overlap(component, closing, window_rad))
    return component.leakage_area_m2 + π * component.orifice_diameter_m^2 / 4 * overlap
end

"""
    valve_plate_mass_flow(component, area_m2, pressure_difference_Pa, average_density)

질량 유량 ṁ [kg/s]와 편미분 ∂ṁ/∂Δp, ∂ṁ/∂ρ̄를 반환한다.
"""
function valve_plate_mass_flow(component::ValvePlateOrificeIL, area_m2, pressure_difference_Pa, average_density)
    discharge = component.discharge_coefficient
    # Δp_c = c ρ̄, c = π/(8S) (Re_c ν/C_d)².
    critical_factor = π / (8 * area_m2) *
        (component.critical_reynolds * component.fluid.kinematic_viscosity_m2_s / discharge)^2
    critical_Pa = critical_factor * average_density
    flow_factor = sqrt(2.0) * discharge * area_m2
    squared_sum = pressure_difference_Pa^2 + critical_Pa^2
    root_density = sqrt(average_density)
    mass_flow_kg_s = flow_factor * pressure_difference_Pa * squared_sum^(-1 / 4) * root_density
    slope_difference = flow_factor * root_density * squared_sum^(-5 / 4) *
        (squared_sum - pressure_difference_Pa^2 / 2)
    slope_density = flow_factor * pressure_difference_Pa * squared_sum^(-5 / 4) *
        (squared_sum / (2 * root_density) - root_density * critical_factor * critical_Pa / 2)
    return mass_flow_kg_s, slope_difference, slope_density
end

@inline function evaluate!(residual, jacobian, component::ValvePlateOrificeIL, view, point, mode)
    fluid = component.fluid
    area_m2 = valve_plate_orifice_area(component, input(point, view, 1))
    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    average_density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    mass_flow_kg_s, slope_difference, slope_density = valve_plate_mass_flow(component, area_m2,
        pressure_a_Pa - pressure_b_Pa, average_density)
    slope_a = slope_difference + slope_density * liquid_density_slope(fluid, pressure_a_Pa) / 2
    slope_b = -slope_difference + slope_density * liquid_density_slope(fluid, pressure_b_Pa) / 2
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end
