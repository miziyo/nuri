# 503n 구형 유압 원심 펌프. 토출 P, 흡입 T, 축 S 순이다.
"""
    CentrifugalPumpH(; first_coefficient=326.8, second_coefficient=3.104e4,
        third_coefficient=1.097e7, fourth_coefficient=2.136e5, correction=0.8,
        design_flow_m3_s=130/60000, reference_speed_rad_s=1770π/30, energy_model=:passive, ...)

기준 회전 속도에서의 다항식과 상사 법칙으로 유량 [m³/s]과 토크 [N·m]를 계산한다.
양정 한계를 넘으면 누설 저항을 쓴다. 정지·역회전에서 마찰은 회전 방향에 맞춰 작용한다.
:simscape_r2026a는 부호와 무관하게 양의 무부하 토크를 쓰는 비교용 모델이다.
"""
struct CentrifugalPumpH <: Component
    euler_constant::Float64
    euler_slope::Float64
    shutoff::Float64
    linear_loss::Float64
    quadratic_loss::Float64
    free_flow_m3_s::Float64
    reference_speed_rad_s::Float64
    leakage_resistance_Pa_s_m3::Float64
    no_load_torque_N_m::Float64
    torque_pressure_m3::Float64
    energy_model::Symbol
    fluid::HydraulicFluid
end

function CentrifugalPumpH(; first_coefficient=326.8, second_coefficient=3.104e4, third_coefficient=1.097e7,
        fourth_coefficient=2.136e5, correction=0.8, design_flow_m3_s=130 / 60000,
        reference_speed_rad_s=1770π / 30, reference_density_kg_m3=920, leakage_resistance_Pa_s_m3=1e8,
        no_load_torque_N_m=0.1, torque_pressure_m3=1e-6, energy_model=:passive)
    k = positive_liquid_parameter(correction, :correction)
    a = k * positive_liquid_parameter(first_coefficient, :first_coefficient)
    b = k * positive_liquid_parameter(second_coefficient, :second_coefficient)
    c = positive_liquid_parameter(third_coefficient, :third_coefficient)
    d = positive_liquid_parameter(fourth_coefficient, :fourth_coefficient)
    q = positive_liquid_parameter(design_flow_m3_s, :design_flow_m3_s)
    speed = positive_liquid_parameter(reference_speed_rad_s, :reference_speed_rad_s)
    # 밀도비를 곱하면 기준 밀도는 소거된다.
    positive_liquid_parameter(reference_density_kg_m3, :reference_density_kg_m3)
    resistance = positive_liquid_parameter(leakage_resistance_Pa_s_m3, :leakage_resistance_Pa_s_m3)
    torque = liquid_parameter(no_load_torque_N_m, :no_load_torque_N_m)
    friction = liquid_parameter(torque_pressure_m3, :torque_pressure_m3)
    if torque < 0 || friction < 0
        throw(ArgumentError("shaft friction must be nonnegative"))
    end
    model = liquid_choice(energy_model, :energy_model, (:passive, :simscape_r2026a))
    limit = positive_liquid_parameter(a - d * q^2, :shutoff_head)
    slope = positive_liquid_parameter(b - 2 * d * q, :decreasing_head_slope)
    quadratic = positive_liquid_parameter(c + d, :quadratic_loss)
    free = 2 * limit / (slope + sqrt(slope^2 + 4 * quadratic * limit))
    positive_liquid_parameter(free, :free_flow_m3_s)
    return CentrifugalPumpH(a, b, limit, slope, quadratic, free, speed, resistance, torque, friction,
        model, DEFAULT_HYDRAULIC_FLUID)
end

port_domains(::CentrifugalPumpH) = (Hydraulic, Hydraulic, MechanicalRotational)
is_linear(::CentrifugalPumpH) = false

function with_domain_parameters(c::CentrifugalPumpH, ports)
    return CentrifugalPumpH(c.euler_constant, c.euler_slope, c.shutoff, c.linear_loss, c.quadratic_loss,
        c.free_flow_m3_s, c.reference_speed_rad_s, c.leakage_resistance_Pa_s_m3, c.no_load_torque_N_m,
        c.torque_pressure_m3, c.energy_model, ports[1])
end

@inline function centrifugal_performance_h(c, pressure, speed)
    rho = c.fluid.density_kg_m3
    s = speed / c.reference_speed_rad_s
    resistance = c.leakage_resistance_Pa_s_m3
    base = c.no_load_torque_N_m + zero(speed)
    passive = c.energy_model === :passive
    direction = passive ? tanh(80000 * s) : 1 + zero(speed)
    if dual_value(s) <= 0
        return pressure / resistance, base * direction
    end
    if dual_value(pressure) < 0
        return pressure / resistance - s * c.free_flow_m3_s, base * direction
    end
    friction = (base + c.torque_pressure_m3 * pressure) * direction
    margin = c.shutoff * s^2 - pressure / rho
    if dual_value(margin) <= 0
        return -rho * margin / resistance, friction
    end
    # Q ≥ 0는 토출량이다. Δp/ρ = H s² − B s Q − C Q²를 유리화하여 푼다.
    # 속도로 나누지 않으므로 정지 직전의 토크도 유한하다.
    linear = c.linear_loss * s
    delivery = 2 * margin / (linear + sqrt(linear^2 + 4 * c.quadratic_loss * margin))
    load = rho * (c.euler_constant * s - c.euler_slope * delivery) * delivery / c.reference_speed_rad_s
    return -delivery, load + friction
end

@inline function evaluate!(residual, jacobian, c::CentrifugalPumpH, view, point, mode)
    p, speed = seed_duals((across_difference(point, view), across(point, view, 3)))
    flow, torque = centrifugal_performance_h(c, p, speed)
    if jacobian isa JacobianPatternRecorder
        return stamp_hydraulic_drive!(residual, jacobian, view, flow.value, torque.value, 1.0, 1.0, 1.0, 1.0)
    end
    return stamp_hydraulic_drive!(residual, jacobian, view, flow.value, torque.value,
        flow.partials[1], flow.partials[2], torque.partials[1], torque.partials[2])
end

register_network_component!("centrifugal_pump_h", CentrifugalPumpH,
    (c_1=:first_coefficient, c_2=:second_coefficient, c_3=:third_coefficient, c_4=:fourth_coefficient,
        c_f=:correction, design_del=:design_flow_m3_s, ref_velocity=:reference_speed_rad_s,
        ref_density=:reference_density_kg_m3, leak_resistance=:leakage_resistance_Pa_s_m3,
        T_const=:no_load_torque_N_m, trq_press_coeff=:torque_pressure_m3, energy_model=:energy_model);
    symbol_keywords=(:energy_model,))
