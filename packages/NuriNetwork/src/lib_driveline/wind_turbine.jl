# Driveline Wind Turbine: 일률 계수 C_P(λ) 표로 바람이 회전자를 돌리는 토크를 낸다.

"""
    WindTurbine(; rotor_radius_m=40, air_density_kg_m3=1.225, tip_speed_ratio=[2, 4, 6, 8, 10, 12],
                power_coefficient=[0.05, 0.25, 0.42, 0.45, 0.38, 0.25])

Simscape Driveline Wind Turbine (피치각 고정). 포트는 R (회전자 축)이고 하우징은 기준에 고정한다. 입력 u₁은 풍속 V [m/s]다.
Simscape 기록 (PC, 2026-12-24)에 맞춘 식: 풍속과 회전 속도를 0.01로 매끄럽게 한다 (V_s² = V² + 0.01²,
Ω_s = √(Ω² + 0.01²)). 날개 끝 속도비 λ = Ω R V/V_s², 바람 일률 P = ½ ρ π R² V_s³ C_P(λ), 회전자 토크 τ = P/Ω_s다.
C_P는 구간 선형 표이고 표 밖은 끝 값이다. V ≤ 0이면 τ = 0이다.
토크는 R을 앞으로 돌린다 (q_R = −τ). 표의 λ는 모두 양수다.
"""
struct WindTurbine <: Component
    rotor_radius_m::Float64
    air_density_kg_m3::Float64
    power_curve::TabulatedCurve

    function WindTurbine(; rotor_radius_m=40, air_density_kg_m3=1.225, tip_speed_ratio=[2.0, 4.0, 6.0, 8.0, 10.0, 12.0],
                         power_coefficient=[0.05, 0.25, 0.42, 0.45, 0.38, 0.25])
        rotor_radius_m = checked_positive_parameter(rotor_radius_m, :rotor_radius_m)
        air_density_kg_m3 = checked_positive_parameter(air_density_kg_m3, :air_density_kg_m3)
        if any(ratio -> ratio <= 0, tip_speed_ratio)
            throw(ArgumentError("tip_speed_ratio must be positive"))
        end
        power_curve = TabulatedCurve(tip_speed_ratio, power_coefficient; extrapolation=:nearest)
        return new(rotor_radius_m, air_density_kg_m3, power_curve)
    end
end

port_domains(::WindTurbine) = (MechanicalRotational,)
component_inputs(::WindTurbine) = 1
is_linear(::WindTurbine) = false

const WIND_TURBINE_SMOOTHING = 0.01

"""
    wind_turbine_torque(turbine, rotor_rad_s, wind_m_s)

회전자 토크 τ [N·m]와 dτ/dΩ를 반환한다.
"""
@inline function wind_turbine_torque(turbine::WindTurbine, rotor_rad_s, wind_m_s)
    if wind_m_s <= 0
        return 0.0, 0.0
    end
    radius_m = turbine.rotor_radius_m
    wind_squared = wind_m_s^2 + WIND_TURBINE_SMOOTHING^2
    rotor_smooth = sqrt(rotor_rad_s^2 + WIND_TURBINE_SMOOTHING^2)
    tip_speed_ratio = rotor_rad_s * radius_m * wind_m_s / wind_squared
    coefficient, slope = curve_value_slope(turbine.power_curve, tip_speed_ratio)
    scale = 0.5 * turbine.air_density_kg_m3 * pi * radius_m^2 * wind_squared^1.5
    power_W = scale * coefficient
    # dλ/dΩ = R V/V_s².
    power_slope = scale * slope * radius_m * wind_m_s / wind_squared
    torque_N_m = power_W / rotor_smooth
    # dτ/dΩ = (dP/dΩ)/Ω_s − P Ω/Ω_s³.
    return torque_N_m, power_slope / rotor_smooth - power_W * rotor_rad_s / rotor_smooth^3
end

@inline function evaluate!(residual, jacobian, turbine::WindTurbine, view, point, mode)
    rotor_rad_s = across(point, view, 1)
    torque_N_m, slope = wind_turbine_torque(turbine, rotor_rad_s, input(point, view, 1))
    # q_R = −τ(Ω) = −s Ω − (τ − s Ω).
    return evaluate_dissipator!(residual, jacobian, view, point, -slope, -torque_N_m + slope * rotor_rad_s)
end
