# Driveline 프로펠러 2종 (Aerodynamic Propeller, Marine Propeller)을 조립한다.
#
# 포트는 (R 축 회전, A 축 방향 병진)이고 케이싱은 기준에 고정한다. 회전수 n = Ω/(2π) [rev/s],
# 지름 D [m], 유체 밀도 ρ [kg/m³], 전진비 J = V / (n D) (V는 A의 속도)로
#
#   추력 F = ρ D⁴ K_T(J) n |n|,  토크 Q = ρ D⁵ K_Q(J) n |n|
#
# 이다. 추력은 A를 앞으로 민다 (q_A = −F), 축은 토크를 받는다 (q_R = Q).
# |n| < n_th에서는 J = V n / (n_th² D)로 바꿔 n = 0의 0 나눗셈을 피한다 (|n| = n_th에서 연속).

"""
    Propeller(thrust_curve, torque_curve, diameter_m, density_kg_m3, speed_threshold_rev_s)

전진비 J의 표 함수 K_T(J), K_Q(J)로 추력과 토크를 내는 프로펠러다.
생성자는 `AerodynamicPropeller`, `MarinePropeller`다.
"""
struct Propeller <: Component
    thrust_curve::TabulatedCurve
    torque_curve::TabulatedCurve
    diameter_m::Float64
    density_kg_m3::Float64
    speed_threshold_rev_s::Float64
end

"""
    AerodynamicPropeller(; diameter_m=1.5, density_kg_m3=1.225, advance_ratio=[0, 0.4, 0.8, 1.2],
                         thrust_coefficient=[0.12, 0.10, 0.06, 0.0], power_coefficient=[0.05, 0.048, 0.04, 0.015],
                         speed_threshold_rev_s=0.1)

Simscape Driveline Aerodynamic Propeller. 추력 계수 C_T(J)와 일률 계수 C_P(J)로 F = C_T ρ n² D⁴,
일률 P = C_P ρ n³ D⁵, 토크 Q = P / Ω = C_P/(2π) ρ n² D⁵다. 표 밖은 끝 값이다.
"""
function AerodynamicPropeller(; diameter_m=1.5, density_kg_m3=1.225, advance_ratio=[0.0, 0.4, 0.8, 1.2],
                              thrust_coefficient=[0.12, 0.10, 0.06, 0.0],
                              power_coefficient=[0.05, 0.048, 0.04, 0.015], speed_threshold_rev_s=0.1)
    thrust_curve = TabulatedCurve(advance_ratio, thrust_coefficient; extrapolation=:nearest)
    # K_Q = C_P / (2π).
    torque_curve = TabulatedCurve(advance_ratio, power_coefficient ./ (2pi); extrapolation=:nearest)
    return Propeller(thrust_curve, torque_curve, checked_positive_parameter(diameter_m, :diameter_m),
        checked_positive_parameter(density_kg_m3, :density_kg_m3),
        checked_positive_parameter(speed_threshold_rev_s, :speed_threshold_rev_s))
end

"""
    MarinePropeller(; diameter_m=0.5, density_kg_m3=1025, advance_ratio=[0, 0.3, 0.6, 0.9],
                    thrust_coefficient=[0.45, 0.35, 0.22, 0.07], torque_coefficient=[0.06, 0.05, 0.036, 0.016],
                    speed_threshold_rev_s=0.1)

Simscape Driveline Marine Propeller (첫 사분면 K_T, K_Q 표). F = K_T ρ n² D⁴, Q = K_Q ρ n² D⁵다. 표 밖은 끝 값이다.
"""
function MarinePropeller(; diameter_m=0.5, density_kg_m3=1025.0, advance_ratio=[0.0, 0.3, 0.6, 0.9],
                         thrust_coefficient=[0.45, 0.35, 0.22, 0.07], torque_coefficient=[0.06, 0.05, 0.036, 0.016],
                         speed_threshold_rev_s=0.1)
    thrust_curve = TabulatedCurve(advance_ratio, thrust_coefficient; extrapolation=:nearest)
    torque_curve = TabulatedCurve(advance_ratio, torque_coefficient; extrapolation=:nearest)
    return Propeller(thrust_curve, torque_curve, checked_positive_parameter(diameter_m, :diameter_m),
        checked_positive_parameter(density_kg_m3, :density_kg_m3),
        checked_positive_parameter(speed_threshold_rev_s, :speed_threshold_rev_s))
end

port_domains(::Propeller) = (MechanicalRotational, MechanicalTranslational)
is_linear(::Propeller) = false

"""
    propeller_loads(propeller, shaft_rad_s, axial_m_s)

추력 F [N], 토크 Q [N·m]와 편미분 (∂F/∂Ω, ∂F/∂V, ∂Q/∂Ω, ∂Q/∂V)을 반환한다.
"""
@inline function propeller_loads(propeller::Propeller, shaft_rad_s, axial_m_s)
    diameter_m = propeller.diameter_m
    threshold = propeller.speed_threshold_rev_s
    revolutions = shaft_rad_s / (2pi)
    # 전진비 J와 편미분 ∂J/∂n, ∂J/∂V.
    if abs(revolutions) >= threshold
        advance = axial_m_s / (revolutions * diameter_m)
        advance_by_revolutions = -axial_m_s / (revolutions^2 * diameter_m)
        advance_by_axial = 1 / (revolutions * diameter_m)
    else
        advance = axial_m_s * revolutions / (threshold^2 * diameter_m)
        advance_by_revolutions = axial_m_s / (threshold^2 * diameter_m)
        advance_by_axial = revolutions / (threshold^2 * diameter_m)
    end
    thrust_coefficient, thrust_slope = curve_value_slope(propeller.thrust_curve, advance)
    torque_coefficient, torque_slope = curve_value_slope(propeller.torque_curve, advance)
    # g = n |n|, dg/dn = 2 |n|.
    signed_square = revolutions * abs(revolutions)
    square_slope = 2 * abs(revolutions)
    thrust_scale = propeller.density_kg_m3 * diameter_m^4
    torque_scale = propeller.density_kg_m3 * diameter_m^5
    thrust_N = thrust_scale * thrust_coefficient * signed_square
    torque_N_m = torque_scale * torque_coefficient * signed_square
    # dn/dΩ = 1/(2π).
    thrust_by_shaft = thrust_scale * (thrust_coefficient * square_slope +
        thrust_slope * advance_by_revolutions * signed_square) / (2pi)
    thrust_by_axial = thrust_scale * thrust_slope * advance_by_axial * signed_square
    torque_by_shaft = torque_scale * (torque_coefficient * square_slope +
        torque_slope * advance_by_revolutions * signed_square) / (2pi)
    torque_by_axial = torque_scale * torque_slope * advance_by_axial * signed_square
    return thrust_N, torque_N_m, (thrust_by_shaft, thrust_by_axial, torque_by_shaft, torque_by_axial)
end

@inline function evaluate!(residual, jacobian, propeller::Propeller, view, point, mode)
    thrust_N, torque_N_m, slopes = propeller_loads(propeller, across(point, view, 1), across(point, view, 2))
    shaft_node = port_node(view, 1)
    axial_node = port_node(view, 2)
    add_flow!(residual, view, 1, torque_N_m)
    add_flow!(residual, view, 2, -thrust_N)
    add_jacobian!(jacobian, shaft_node, shaft_node, slopes[3])
    add_jacobian!(jacobian, shaft_node, axial_node, slopes[4])
    add_jacobian!(jacobian, axial_node, shaft_node, -slopes[1])
    add_jacobian!(jacobian, axial_node, axial_node, -slopes[2])
    return nothing
end
