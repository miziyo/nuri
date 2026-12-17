# Driveline Torque Converter: 용량 계수 K(SR)와 토크비 TR(SR) 표로 임펠러·터빈 토크를 계산한다.

"""
    TorqueConverter(; speed_ratio=[0, 0.5, 0.8, 0.9, 1, 1.1], torque_ratio=[2.2, 1.6, 1.1, 1, 1, 1],
                    capacity_factor=[12, 12.5, 14, 17, 30, 30], speed_threshold_rad_s=1)

Simscape Driveline Torque Converter. 포트는 (I 임펠러, T 터빈)이고 하우징은 기준에 고정한다.
속도비 SR = ω_T / ω_I [무차원], 용량 계수 K(SR) [rad/s/√(N·m)], 토크비 TR(SR) [무차원]는 표의 구간 선형 함수다.

    τ_I = ω_I |ω_I| / K(SR)²       (I로 들어가는 토크)
    τ_T = −TR(SR) τ_I              (T로 들어가는 토크. 음수는 터빈을 미는 토크)

|ω_I| < ω_th에서는 SR = ω_T ω_I / ω_th²로 바꿔 ω_I = 0의 0 나눗셈을 피한다 (|ω_I| = ω_th에서 연속).
하우징 반력 τ_I + τ_T는 기준이 받는다. K는 양수다.
"""
struct TorqueConverter <: Component
    capacity_curve::TabulatedCurve
    torque_ratio_curve::TabulatedCurve
    speed_threshold_rad_s::Float64

    function TorqueConverter(; speed_ratio=[0.0, 0.5, 0.8, 0.9, 1.0, 1.1],
                             torque_ratio=[2.2, 1.6, 1.1, 1.0, 1.0, 1.0],
                             capacity_factor=[12.0, 12.5, 14.0, 17.0, 30.0, 30.0], speed_threshold_rad_s=1)
        if any(value -> value <= 0, capacity_factor)
            throw(ArgumentError("capacity_factor must be positive"))
        end
        capacity_curve = TabulatedCurve(speed_ratio, capacity_factor; extrapolation=:nearest)
        torque_ratio_curve = TabulatedCurve(speed_ratio, torque_ratio; extrapolation=:nearest)
        speed_threshold_rad_s = finite_mechanical_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
        if speed_threshold_rad_s <= 0
            throw(ArgumentError("speed_threshold_rad_s must be positive"))
        end
        return new(capacity_curve, torque_ratio_curve, speed_threshold_rad_s)
    end
end

port_domains(::TorqueConverter) = (MechanicalRotational, MechanicalRotational)
is_linear(::TorqueConverter) = false

"""
    torque_converter_speed_ratio(component, impeller_rad_s, turbine_rad_s)

속도비 SR과 편미분 (∂SR/∂ω_I, ∂SR/∂ω_T)을 반환한다.
"""
@inline function torque_converter_speed_ratio(component::TorqueConverter, impeller_rad_s, turbine_rad_s)
    threshold_rad_s = component.speed_threshold_rad_s
    if abs(impeller_rad_s) >= threshold_rad_s
        speed_ratio = turbine_rad_s / impeller_rad_s
        return speed_ratio, -turbine_rad_s / impeller_rad_s^2, 1 / impeller_rad_s
    end
    # 느린 임펠러: SR = ω_T ω_I / ω_th².
    speed_ratio = turbine_rad_s * impeller_rad_s / threshold_rad_s^2
    return speed_ratio, turbine_rad_s / threshold_rad_s^2, impeller_rad_s / threshold_rad_s^2
end

"""
    torque_converter_torques(component, impeller_rad_s, turbine_rad_s)

임펠러 토크 τ_I, 터빈 유입 토크 τ_T와 편미분 (∂τ_I/∂ω_I, ∂τ_I/∂ω_T, ∂τ_T/∂ω_I, ∂τ_T/∂ω_T)을 반환한다.
"""
@inline function torque_converter_torques(component::TorqueConverter, impeller_rad_s, turbine_rad_s)
    speed_ratio, ratio_by_impeller, ratio_by_turbine =
        torque_converter_speed_ratio(component, impeller_rad_s, turbine_rad_s)
    capacity, capacity_slope = curve_value_slope(component.capacity_curve, speed_ratio)
    torque_ratio, torque_ratio_slope = curve_value_slope(component.torque_ratio_curve, speed_ratio)
    # τ_I = g / K², g = ω_I |ω_I|.
    signed_square = impeller_rad_s * abs(impeller_rad_s)
    impeller_torque_N_m = signed_square / capacity^2
    # ∂τ_I/∂SR = −2 g K' / K³.
    impeller_by_ratio = -2 * signed_square * capacity_slope / capacity^3
    impeller_by_impeller = 2 * abs(impeller_rad_s) / capacity^2 + impeller_by_ratio * ratio_by_impeller
    impeller_by_turbine = impeller_by_ratio * ratio_by_turbine
    # τ_T = −TR τ_I.
    turbine_torque_N_m = -torque_ratio * impeller_torque_N_m
    turbine_by_impeller = -torque_ratio_slope * ratio_by_impeller * impeller_torque_N_m -
        torque_ratio * impeller_by_impeller
    turbine_by_turbine = -torque_ratio_slope * ratio_by_turbine * impeller_torque_N_m -
        torque_ratio * impeller_by_turbine
    return impeller_torque_N_m, turbine_torque_N_m,
        (impeller_by_impeller, impeller_by_turbine, turbine_by_impeller, turbine_by_turbine)
end

@inline function evaluate!(residual, jacobian, component::TorqueConverter, view, point, mode)
    impeller_node = port_node(view, 1)
    turbine_node = port_node(view, 2)
    impeller_torque_N_m, turbine_torque_N_m, slopes =
        torque_converter_torques(component, across(point, view, 1), across(point, view, 2))
    add_flow!(residual, view, 1, impeller_torque_N_m)
    add_flow!(residual, view, 2, turbine_torque_N_m)
    add_jacobian!(jacobian, impeller_node, impeller_node, slopes[1])
    add_jacobian!(jacobian, impeller_node, turbine_node, slopes[2])
    add_jacobian!(jacobian, turbine_node, impeller_node, slopes[3])
    add_jacobian!(jacobian, turbine_node, turbine_node, slopes[4])
    return nothing
end
