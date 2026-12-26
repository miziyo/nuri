# Driveline 프로펠러 2종 (Aerodynamic Propeller, Marine Propeller)을 조립한다.
#
# 포트는 R 축 회전, A 몸체의 축 방향 병진, C 유체 흐름의 병진 (reference_port를 켤 때만)이고 케이싱은 기준에 고정한다.
# 회전수 n = Ω/(2π) [rev/s], 지름 D [m], 밀도 ρ [kg/m³], 방향 ε = ±1, 전진 속도 V_a = (v_A − v_C)(1 − w)로
#
#   전진비 J = V_a ε n / (D (n² + n_th²)),  추력 F = ρ D⁴ K_T(J) ε n √(n² + n_th²),
#   토크 Q = ρ D⁵ K_Q(J) n √(n² + n_th²)
#
# 이다 (Simscape 문서의 식). 전진각 표는 β = atan2(V_a, 0.7 π ε n D), V_R² = V_a² + (0.7 π n D)²으로
#
#   F = C_T*(β) π ρ V_R² D² / 8,  Q = C_Q*(β) π ρ V_R² D³ / 8
#
# 이다. 추력은 A를 앞으로 밀고 (q_A = −F, q_C = F), 축은 토크를 받는다 (q_R = Q).

"계수의 다항식 K(J) = p₁ J^(N−1) + … + p_N. J는 [0, 첫 양의 근]으로 자르고 계수는 음수가 되지 않는다."
struct PropellerPolynomial
    coefficients::Vector{Float64}
    first_root::Float64

    PropellerPolynomial(coefficients) = new(Float64.(collect(coefficients)), first_positive_root(coefficients))
end

# 첫 양의 근. 다항식의 값이 처음 부호를 바꾸는 구간을 0.001 간격으로 찾아 이분법으로 좁힌다. 없으면 Inf.
function first_positive_root(coefficients)
    value(x) = evalpoly(x, Tuple(reverse(coefficients)))
    step = 1e-3
    for k in 0:100_000
        low, high = k * step, (k + 1) * step
        if value(low) > 0 && value(high) <= 0
            for _ in 1:60
                middle = (low + high) / 2
                low, high = value(middle) > 0 ? (middle, high) : (low, middle)
            end
            return high
        end
    end
    return Inf
end

@inline function curve_value_slope(polynomial::PropellerPolynomial, x)
    if x <= 0
        return max(polynomial.coefficients[end], 0.0), 0.0
    elseif x >= polynomial.first_root
        return 0.0, 0.0
    end
    value = slope = 0.0
    for coefficient in polynomial.coefficients
        slope = slope * x + value
        value = value * x + coefficient
    end
    return max(value, 0.0), value > 0 ? slope : 0.0
end

"""
    Propeller(thrust_curve, torque_curve, …)

추력 계수와 토크 계수의 곡선으로 추력과 토크를 내는 프로펠러다. 생성자는 `AerodynamicPropeller`, `MarinePropeller`다.
"""
struct Propeller{T} <: Component
    thrust_curve::T
    torque_curve::T
    advance_angle::Bool    # 참이면 곡선의 가로축이 전진각 β [rad]이다.
    diameter_m::Float64
    density_kg_m3::Float64
    speed_threshold_rev_s::Float64
    direction::Float64
    wake_fraction::Float64
    reference_port::Bool
end

# 계수를 주는 방식에 따라 곡선 둘을 만든다. torque_scale은 표의 값을 K_Q나 C_Q*로 바꾸는 배수다.
function build_propeller(; parameterization, constants, polynomials, tables, angle_tables, torque_scale, extrapolation,
                         diameter_m, density_kg_m3, speed_threshold_rev_s, direction, wake_fraction, reference_port)
    if parameterization == :table
        advance_ratio, thrust, torque = tables
        curves = (TabulatedCurve(advance_ratio, thrust; extrapolation),
            TabulatedCurve(advance_ratio, vec(torque) .* torque_scale; extrapolation))
    elseif parameterization == :constant
        curves = PropellerPolynomial.(([constants[1]], [constants[2] * torque_scale]))
    elseif parameterization == :polynomial
        curves = PropellerPolynomial.((vec(polynomials[1]), vec(polynomials[2]) .* torque_scale))
    elseif parameterization == :advance_angle
        angles_rad, thrust, torque = angle_tables
        curves = (TabulatedCurve(angles_rad, thrust; extrapolation), TabulatedCurve(angles_rad, torque; extrapolation))
    else
        throw(ArgumentError("parameterization must be :table, :constant, :polynomial or :advance_angle"))
    end
    if direction ∉ (:positive, :negative)
        throw(ArgumentError("direction must be :positive or :negative"))
    end
    return Propeller(curves..., parameterization == :advance_angle, checked_positive_parameter(diameter_m, :diameter_m),
        checked_positive_parameter(density_kg_m3, :density_kg_m3),
        checked_positive_parameter(speed_threshold_rev_s, :speed_threshold_rev_s), direction == :positive ? 1.0 : -1.0,
        finite_mechanical_parameter(wake_fraction, :wake_fraction), reference_port)
end

const PROPELLER_ANGLES_RAD = deg2rad.(collect(range(0, 360; length=10)))

"""
    AerodynamicPropeller(; diameter_m=1.5, density_kg_m3=1.225, parameterization=:table, advance_ratio=[0, 0.4, 0.8, 1.2],
                         thrust_coefficient=[0.12, 0.10, 0.06, 0.0], power_coefficient=[0.05, 0.048, 0.04, 0.015],
                         speed_threshold_rev_s=0.001, direction=:positive, …)

Simscape Driveline Aerodynamic Propeller. 추력 계수 K_T(J)와 일률 계수 K_P(J)로 F = K_T ρ n² D⁴,
일률 P = K_P ρ n³ D⁵, 토크 Q = P / Ω = K_P/(2π) ρ n² D⁵다. `parameterization`이 계수를 주는 방식을 고른다.

- `:table`: 전진비 표 `advance_ratio`, `thrust_coefficient`, `power_coefficient`. 표 밖은 `extrapolation`이 정한다.
- `:constant`: 상수 `thrust_constant`, `power_constant`.
- `:polynomial`: J의 다항식 (높은 차수부터) `thrust_polynomial`, `power_polynomial`.
- `:advance_angle`: 전진각 β [rad]의 표 `advance_angle_rad`, `thrust_star`, `torque_star`.

`direction=:negative`이면 음의 회전이 양의 추력을 낸다. `reference_port`를 켜면 유체의 속도를 받는 포트 C가 생긴다.
"""
function AerodynamicPropeller(; diameter_m=1.5, density_kg_m3=1.225, parameterization=:table,
                              advance_ratio=[0.0, 0.4, 0.8, 1.2], thrust_coefficient=[0.12, 0.10, 0.06, 0.0],
                              power_coefficient=[0.05, 0.048, 0.04, 0.015], thrust_constant=0.15, power_constant=0.13,
                              thrust_polynomial=[0.002, 0.0006, -0.0509, 0.0617],
                              power_polynomial=[-0.0752, 0.0577, -0.0622, 0.16], advance_angle_rad=PROPELLER_ANGLES_RAD,
                              thrust_star=0.24 .* sind.(range(0, 360; length=10) .- 200),
                              torque_star=0.03 .* sind.(range(0, 360; length=10) .- 200), extrapolation=:nearest,
                              speed_threshold_rev_s=0.001, direction=:positive, reference_port=false)
    return build_propeller(; parameterization, constants=(thrust_constant, power_constant),
        polynomials=(thrust_polynomial, power_polynomial), tables=(advance_ratio, thrust_coefficient, power_coefficient),
        angle_tables=(advance_angle_rad, thrust_star, torque_star), torque_scale=1 / (2pi), extrapolation, diameter_m,
        density_kg_m3, speed_threshold_rev_s, direction, wake_fraction=0, reference_port)
end

"""
    MarinePropeller(; diameter_m=0.5, density_kg_m3=1025, parameterization=:table, advance_ratio=[0, 0.3, 0.6, 0.9],
                    thrust_coefficient=[0.45, 0.35, 0.22, 0.07], torque_coefficient=[0.06, 0.05, 0.036, 0.016],
                    speed_threshold_rev_s=0.001, wake_fraction=0, direction=:positive, …)

Simscape Driveline Marine Propeller. F = K_T ρ n² D⁴, Q = K_Q ρ n² D⁵다. `parameterization`의 선택은
`AerodynamicPropeller`와 같고, 일률 계수 대신 토크 계수 (`torque_constant`, `torque_polynomial`)를 받는다.
전진 속도는 배의 속도에 (1 − `wake_fraction`)을 곱한 값이다.
"""
function MarinePropeller(; diameter_m=0.5, density_kg_m3=1025.0, parameterization=:table,
                         advance_ratio=[0.0, 0.3, 0.6, 0.9], thrust_coefficient=[0.45, 0.35, 0.22, 0.07],
                         torque_coefficient=[0.06, 0.05, 0.036, 0.016], thrust_constant=0.25, torque_constant=0.05,
                         thrust_polynomial=[0.08, -0.19, -0.25, 0.37], torque_polynomial=[0.0043, -0.021, -0.03, 0.05],
                         advance_angle_rad=PROPELLER_ANGLES_RAD,
                         thrust_star=0.2 .* sind.(range(0, 360; length=10) .- 200),
                         torque_star=0.015 .* sind.(range(0, 360; length=10) .- 200), extrapolation=:nearest,
                         speed_threshold_rev_s=0.001, wake_fraction=0, direction=:positive, reference_port=false)
    return build_propeller(; parameterization, constants=(thrust_constant, torque_constant),
        polynomials=(thrust_polynomial, torque_polynomial), tables=(advance_ratio, thrust_coefficient, torque_coefficient),
        angle_tables=(advance_angle_rad, thrust_star, torque_star), torque_scale=1.0, extrapolation, diameter_m,
        density_kg_m3, speed_threshold_rev_s, direction, wake_fraction, reference_port)
end

port_domains(propeller::Propeller) = propeller.reference_port ?
    (MechanicalRotational, MechanicalTranslational, MechanicalTranslational) : (MechanicalRotational, MechanicalTranslational)
is_linear(::Propeller) = false

"""
    propeller_loads(propeller, shaft_rad_s, axial_m_s)

추력 F [N], 토크 Q [N·m]와 편미분 (∂F/∂Ω, ∂F/∂V, ∂Q/∂Ω, ∂Q/∂V)을 반환한다. V는 유체에 대한 몸체의 축 방향 속도다.
"""
@inline function propeller_loads(propeller::Propeller, shaft_rad_s, axial_m_s)
    advance_m_s = axial_m_s * (1 - propeller.wake_fraction)
    turns = shaft_rad_s / (2pi)
    thrust, torque = propeller.advance_angle ? angle_loads(propeller, turns, advance_m_s) :
        ratio_loads(propeller, turns, advance_m_s)
    # dn/dΩ = 1/(2π), dV_a/dV = 1 − w.
    wake = 1 - propeller.wake_fraction
    return thrust[1], torque[1], (thrust[2] / (2pi), thrust[3] * wake, torque[2] / (2pi), torque[3] * wake)
end

# (값, ∂/∂n, ∂/∂V_a)의 추력과 토크.
@inline function ratio_loads(propeller::Propeller, turns, advance_m_s)
    diameter_m, direction = propeller.diameter_m, propeller.direction
    smooth_squared = turns^2 + propeller.speed_threshold_rev_s^2
    smooth = sqrt(smooth_squared)
    ratio = advance_m_s * direction * turns / (diameter_m * smooth_squared)
    ratio_by_turns = advance_m_s * direction * (propeller.speed_threshold_rev_s^2 - turns^2) / (diameter_m * smooth_squared^2)
    ratio_by_advance = direction * turns / (diameter_m * smooth_squared)
    # g = n √(n² + n_th²).
    square, square_slope = turns * smooth, smooth + turns^2 / smooth
    load(curve, scale) = begin
        coefficient, slope = curve_value_slope(curve, ratio)
        (scale * coefficient * square, scale * (coefficient * square_slope + slope * ratio_by_turns * square),
            scale * slope * ratio_by_advance * square)
    end
    scale = propeller.density_kg_m3 * diameter_m^4
    return load(propeller.thrust_curve, scale * direction), load(propeller.torque_curve, scale * diameter_m)
end

@inline function angle_loads(propeller::Propeller, turns, advance_m_s)
    tip_per_turn = 0.7 * pi * propeller.diameter_m * propeller.direction
    tip_m_s = tip_per_turn * turns
    angle = atan(advance_m_s, tip_m_s)
    if angle < 0
        angle += 2pi
    end
    speed_squared = advance_m_s^2 + tip_m_s^2
    # V_R² ∂β/∂V_a = u, V_R² ∂β/∂u = −V_a (u = 0.7 π ε n D).
    load(curve, scale) = begin
        coefficient, slope = curve_value_slope(curve, angle)
        (scale * coefficient * speed_squared, scale * tip_per_turn * (2 * coefficient * tip_m_s - slope * advance_m_s),
            scale * (2 * coefficient * advance_m_s + slope * tip_m_s))
    end
    scale = pi * propeller.density_kg_m3 * propeller.diameter_m^2 / 8
    return load(propeller.thrust_curve, scale), load(propeller.torque_curve, scale * propeller.diameter_m)
end

@inline function evaluate!(residual, jacobian, propeller::Propeller, view, point, mode)
    current_m_s = propeller.reference_port ? across(point, view, 3) : 0.0
    thrust_N, torque_N_m, slopes = propeller_loads(propeller, across(point, view, 1), across(point, view, 2) - current_m_s)
    shaft_node = port_node(view, 1)
    add_flow!(residual, view, 1, torque_N_m)
    add_flow!(residual, view, 2, -thrust_N)
    add_jacobian!(jacobian, shaft_node, shaft_node, slopes[3])
    if propeller.reference_port
        add_flow!(residual, view, 3, thrust_N)
    end
    # 병진 포트는 A (+1)와 C (−1)다.
    for (port, sign) in ((2, 1.0), (3, -1.0))
        if port == 3 && !propeller.reference_port
            break
        end
        node = port_node(view, port)
        add_jacobian!(jacobian, shaft_node, node, sign * slopes[4])
        add_jacobian!(jacobian, node, shaft_node, -sign * slopes[1])
        for (other, other_sign) in ((2, 1.0), (3, -1.0))
            if other == 2 || propeller.reference_port
                add_jacobian!(jacobian, node, port_node(view, other), -sign * other_sign * slopes[2])
            end
        end
    end
    return nothing
end
