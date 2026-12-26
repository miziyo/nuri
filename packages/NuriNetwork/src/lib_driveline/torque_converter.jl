# Driveline Torque Converter: 용량 계수 K(SR)와 토크비 TR(SR) 표로 임펠러·터빈 토크를 계산한다.

"""
    TorqueConverter(; speed_ratio=[0, 0.5, 0.8, 0.9, 1, 1.1], torque_ratio=[2.2, 1.6, 1.1, 1, 1, 1],
                    capacity_factor=[12, 12.5, 14, 17, 30, 30], speed_threshold_rad_s=1, extrapolation=:nearest)

Simscape Driveline Torque Converter. 포트는 (I 임펠러, T 터빈)이고 하우징은 기준에 고정한다.
속도비 SR = ω_T / ω_I [무차원], 용량 계수 K(SR) [rad/s/√(N·m)], 토크비 TR(SR) [무차원]는 표의 구간 선형 함수다.

    τ_I = ω_I |ω_I| tanh((1 − SR)/0.0025) / K(SR)²       (I로 들어가는 토크)
    τ_T = −TR(SR) τ_I              (T로 들어가는 토크. 음수는 터빈을 미는 토크)

|ω_I| < ω_th에서는 SR = ω_T ω_I / ω_th²로 바꿔 ω_I = 0의 0 나눗셈을 피한다 (|ω_I| = ω_th에서 연속).
하우징 반력 τ_I + τ_T는 기준이 받는다. K는 양수다. tanh 인자는 SR = 1 근처에서 토크를 0으로 보낸다
표 밖은 `extrapolation`이 정한다 (`:nearest` 끝 값, `:linear` 직선)
(Simscape 기록, PC 2026-12-24, docs/problems/174-pc-driveline-comparison.md).
"""
struct TorqueConverter <: Component
    capacity_curve::TabulatedCurve
    torque_ratio_curve::TabulatedCurve
    speed_threshold_rad_s::Float64

    function TorqueConverter(; speed_ratio=[0.0, 0.5, 0.8, 0.9, 1.0, 1.1],
                             torque_ratio=[2.2, 1.6, 1.1, 1.0, 1.0, 1.0],
                             capacity_factor=[12.0, 12.5, 14.0, 17.0, 30.0, 30.0], speed_threshold_rad_s=1,
                             extrapolation=:nearest)
        if any(value -> value <= 0, capacity_factor)
            throw(ArgumentError("capacity_factor must be positive"))
        end
        capacity_curve = TabulatedCurve(speed_ratio, capacity_factor; extrapolation)
        torque_ratio_curve = TabulatedCurve(speed_ratio, torque_ratio; extrapolation)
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

const TORQUE_CONVERTER_LOCKUP_WIDTH = 0.0025

"""
    torque_converter_torques(component, impeller_rad_s, turbine_rad_s)

임펠러 토크 τ_I, 터빈 유입 토크 τ_T와 편미분 (∂τ_I/∂ω_I, ∂τ_I/∂ω_T, ∂τ_T/∂ω_I, ∂τ_T/∂ω_T)을 반환한다.
"""
@inline function torque_converter_torques(component::TorqueConverter, impeller_rad_s, turbine_rad_s)
    speed_ratio, ratio_by_impeller, ratio_by_turbine =
        torque_converter_speed_ratio(component, impeller_rad_s, turbine_rad_s)
    capacity, capacity_slope = curve_value_slope(component.capacity_curve, speed_ratio)
    torque_ratio, torque_ratio_slope = curve_value_slope(component.torque_ratio_curve, speed_ratio)
    # τ_I = g s / K², g = ω_I |ω_I|, s = tanh((1 − SR)/w).
    signed_square = impeller_rad_s * abs(impeller_rad_s)
    lockup = tanh((1 - speed_ratio) / TORQUE_CONVERTER_LOCKUP_WIDTH)
    lockup_slope = -(1 - lockup^2) / TORQUE_CONVERTER_LOCKUP_WIDTH
    impeller_torque_N_m = signed_square * lockup / capacity^2
    # ∂τ_I/∂SR = g (s' K − 2 s K') / K³.
    impeller_by_ratio = signed_square * (lockup_slope * capacity - 2 * lockup * capacity_slope) / capacity^3
    impeller_by_impeller = 2 * abs(impeller_rad_s) * lockup / capacity^2 + impeller_by_ratio * ratio_by_impeller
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

"""
    TwoModeTorqueConverter(; speed_ratio=[0, 0.5, 0.6, 0.7, 0.8, 0.87, 0.92, 0.94, 0.96, 0.97, 1],
        torque_ratio=[2.232, 1.5462, 1.4058, 1.2746, 1.1528, 1.0732, 1.0192, 1, 1, 1, 1],
        drive_capacity_N_m_rpm2=1e-4 [0.72558, …, 0], coast_speed_ratio=speed_ratio,
        coast_capacity_N_m_rpm2=1e-4 [0.5079, …, 0], speed_band_rpm=1, speed_threshold_rad_s=1e-3)

Simscape Driveline Torque Converter의 기본 역구동 모델 (two-mode). 포트는 (I 임펠러, T 터빈)이고 하우징은 기준이다.
속도는 rpm으로 바꿔 용량 계수 CF [N·m/rpm²]에 쓴다. 토크는 포트로 들어가는 토크다 (`TorqueConverter`와 같은 규약).

- 구동 (모드 1): SR = ω_T / ω_I,  τ_I = CF_drive(SR) ω_I |ω_I|,  τ_T = −TR(SR) τ_I
- 역구동 (모드 2): SR = ω_I / ω_T,  τ_T = CF_coast(SR) ω_T |ω_T|,  τ_I = −τ_T  (토크비 1)

모드는 띠 Δω로 바뀐다: 구동 → 역구동은 ω_T > ω_I + Δω, 역구동 → 구동은 ω_T < ω_I − Δω. 띠 안 (SR > 1)에서는
현재 모드 표를 선형 외삽한다. 처음 모드는 구동이다. 전환 조건, 역구동 토크비 1, 부호는 MATLAB 탐침
(2026-12-22, ω_I = 1000 rpm, Δω = 1, 50 rpm)으로 확인했다. 분모 속도가 ω_th보다 작으면 SR = ω_num ω_den / ω_th²로
0 나눗셈을 피한다.
"""
struct TwoModeTorqueConverter <: Component
    drive_capacity::TabulatedCurve
    torque_ratio_curve::TabulatedCurve
    coast_capacity::TabulatedCurve
    speed_band_rad_s::Float64
    speed_threshold_rad_s::Float64

    function TwoModeTorqueConverter(; speed_ratio=[0.0, 0.5, 0.6, 0.7, 0.8, 0.87, 0.92, 0.94, 0.96, 0.97, 1.0],
                                    torque_ratio=[2.232, 1.5462, 1.4058, 1.2746, 1.1528, 1.0732, 1.0192, 1.0, 1.0, 1.0, 1.0],
                                    drive_capacity_N_m_rpm2=1e-4 .* [0.72558, 0.66322, 0.63463, 0.59042, 0.51331,
                                        0.4144, 0.29287, 0.22444, 0.12186, 0.04386, 0.0],
                                    coast_speed_ratio=speed_ratio,
                                    coast_capacity_N_m_rpm2=1e-4 .* [0.5079, 0.4643, 0.4442, 0.4133, 0.3593,
                                        0.2901, 0.205, 0.1571, 0.0853, 0.0307, 0.0],
                                    speed_band_rpm=1, speed_threshold_rad_s=1e-3)
        # CF [N·m/rpm²] → [N·m/(rad/s)²]: rpm = ω 30/π.
        rpm_squared = (30 / pi)^2
        drive_capacity = TabulatedCurve(speed_ratio, rpm_squared .* drive_capacity_N_m_rpm2)
        coast_capacity = TabulatedCurve(coast_speed_ratio, rpm_squared .* coast_capacity_N_m_rpm2)
        torque_ratio_curve = TabulatedCurve(speed_ratio, torque_ratio)
        speed_band_rad_s = checked_positive_parameter(speed_band_rpm, :speed_band_rpm) * pi / 30
        return new(drive_capacity, torque_ratio_curve, coast_capacity, speed_band_rad_s,
            checked_positive_parameter(speed_threshold_rad_s, :speed_threshold_rad_s))
    end
end

port_domains(::TwoModeTorqueConverter) = (MechanicalRotational, MechanicalRotational)
is_linear(::TwoModeTorqueConverter) = false
initial_mode(::TwoModeTorqueConverter) = 1
component_guards(::TwoModeTorqueConverter) = 1
guard_directions(::TwoModeTorqueConverter) = (1,)
next_mode(::TwoModeTorqueConverter, mode, guard) = mode == 1 ? 2 : 1

# 속도비 SR = num / den과 편미분 (∂SR/∂num, ∂SR/∂den). |den| < ω_th이면 SR = num den / ω_th².
@inline function two_mode_speed_ratio(threshold_rad_s, numerator_rad_s, denominator_rad_s)
    if abs(denominator_rad_s) >= threshold_rad_s
        return numerator_rad_s / denominator_rad_s, 1 / denominator_rad_s, -numerator_rad_s / denominator_rad_s^2
    end
    scale = threshold_rad_s^2
    return numerator_rad_s * denominator_rad_s / scale, denominator_rad_s / scale, numerator_rad_s / scale
end

"""
    two_mode_converter_torques(component, mode, impeller_rad_s, turbine_rad_s)

모드 mode에서 (τ_I, τ_T)와 편미분 (∂τ_I/∂ω_I, ∂τ_I/∂ω_T, ∂τ_T/∂ω_I, ∂τ_T/∂ω_T)을 반환한다.
"""
function two_mode_converter_torques(component::TwoModeTorqueConverter, mode, impeller_rad_s, turbine_rad_s)
    threshold = component.speed_threshold_rad_s
    if mode == 1
        speed_ratio, by_turbine, by_impeller = two_mode_speed_ratio(threshold, turbine_rad_s, impeller_rad_s)
        capacity, capacity_slope = curve_value_slope(component.drive_capacity, speed_ratio)
        torque_ratio, torque_ratio_slope = curve_value_slope(component.torque_ratio_curve, speed_ratio)
        signed_square = impeller_rad_s * abs(impeller_rad_s)
        impeller_torque = capacity * signed_square
        # ∂τ_I = CF' ∂SR g + CF 2|ω_I| ∂ω_I.
        impeller_by_impeller = capacity_slope * by_impeller * signed_square + capacity * 2 * abs(impeller_rad_s)
        impeller_by_turbine = capacity_slope * by_turbine * signed_square
        turbine_torque = -torque_ratio * impeller_torque
        turbine_by_impeller = -torque_ratio_slope * by_impeller * impeller_torque - torque_ratio * impeller_by_impeller
        turbine_by_turbine = -torque_ratio_slope * by_turbine * impeller_torque - torque_ratio * impeller_by_turbine
        return impeller_torque, turbine_torque,
            (impeller_by_impeller, impeller_by_turbine, turbine_by_impeller, turbine_by_turbine)
    end
    speed_ratio, by_impeller, by_turbine = two_mode_speed_ratio(threshold, impeller_rad_s, turbine_rad_s)
    capacity, capacity_slope = curve_value_slope(component.coast_capacity, speed_ratio)
    signed_square = turbine_rad_s * abs(turbine_rad_s)
    turbine_torque = capacity * signed_square
    turbine_by_turbine = capacity_slope * by_turbine * signed_square + capacity * 2 * abs(turbine_rad_s)
    turbine_by_impeller = capacity_slope * by_impeller * signed_square
    return -turbine_torque, turbine_torque, (-turbine_by_impeller, -turbine_by_turbine, turbine_by_impeller,
        turbine_by_turbine)
end

@inline function evaluate!(residual, jacobian, component::TwoModeTorqueConverter, view, point, mode)
    impeller_node = port_node(view, 1)
    turbine_node = port_node(view, 2)
    impeller_torque_N_m, turbine_torque_N_m, slopes =
        two_mode_converter_torques(component, mode, across(point, view, 1), across(point, view, 2))
    add_flow!(residual, view, 1, impeller_torque_N_m)
    add_flow!(residual, view, 2, turbine_torque_N_m)
    add_jacobian!(jacobian, impeller_node, impeller_node, slopes[1])
    add_jacobian!(jacobian, impeller_node, turbine_node, slopes[2])
    add_jacobian!(jacobian, turbine_node, impeller_node, slopes[3])
    add_jacobian!(jacobian, turbine_node, turbine_node, slopes[4])
    return nothing
end

@inline function guards!(guard_values, component::TwoModeTorqueConverter, view, point, mode)
    impeller_rad_s = across(point, view, 1)
    turbine_rad_s = across(point, view, 2)
    band = component.speed_band_rad_s
    if mode == 1
        guard_values[view.guards[1]] = turbine_rad_s - impeller_rad_s - band
    else
        guard_values[view.guards[1]] = impeller_rad_s - band - turbine_rad_s
    end
    return nothing
end

# 케이스의 값으로 토크 컨버터를 만든다: 역구동 모델이 두 모드면 `TwoModeTorqueConverter`, 연속이면 `TorqueConverter`.
function torque_converter_from_case(; coast_model=:twomode, continuous_speed_ratio=[0.0, 0.5, 0.8, 0.9, 1.0, 1.1],
        continuous_torque_ratio=[2.2, 1.6, 1.1, 1.0, 1.0, 1.0], capacity_factor=[12.0, 12.5, 14.0, 17.0, 30.0, 30.0],
        extrapolation=:nearest, keywords...)
    if coast_model == :twomode
        return TwoModeTorqueConverter(; keywords...)
    elseif coast_model == :continuous
        return TorqueConverter(; speed_ratio=continuous_speed_ratio, torque_ratio=continuous_torque_ratio, capacity_factor,
            extrapolation)
    end
    throw(ArgumentError("coast_model must be :twomode or :continuous"))
end
