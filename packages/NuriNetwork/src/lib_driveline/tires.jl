# Driveline 타이어: Magic Formula 노면 상호작용, Magic Formula 타이어, 단순 (미끄럼 없는) 타이어.
#
# 포트는 (A 축 회전, H 허브 병진)이다. 타이어 반지름 r [m], 축 각속도 Ω [rad/s], 허브 속도 V [m/s]다.
# 노면 견인력 F_x [N]가 허브를 앞으로 민다: q_H = −F_x, q_A = r F_x (축은 반작용 토크를 받는다).
# 일률 r F_x Ω − F_x V = F_x V_sx (V_sx = r Ω − V)는 미끄럼으로 사라진다.

"""
    MagicFormulaCoefficients(; stiffness_factor=10, shape_factor=1.9, peak_factor=1, curvature_factor=0.97)

Pacejka Magic Formula 계수 (B 강성, C 형상, D 최댓값, E 곡률)다. 정규화 견인력은
f(κ) = D sin(C atan(B κ − E (B κ − atan(B κ))))이고 F_x = N f(κ)이다.
기본값 (B, C, D, E) = (10, 1.9, 1, 0.97)은 마른 아스팔트의 대표값이다.
"""
struct MagicFormulaCoefficients
    stiffness_factor::Float64
    shape_factor::Float64
    peak_factor::Float64
    curvature_factor::Float64

    function MagicFormulaCoefficients(; stiffness_factor=10, shape_factor=1.9, peak_factor=1, curvature_factor=0.97)
        stiffness_factor = finite_mechanical_parameter(stiffness_factor, :stiffness_factor)
        shape_factor = finite_mechanical_parameter(shape_factor, :shape_factor)
        peak_factor = finite_mechanical_parameter(peak_factor, :peak_factor)
        curvature_factor = finite_mechanical_parameter(curvature_factor, :curvature_factor)
        return new(stiffness_factor, shape_factor, peak_factor, curvature_factor)
    end
end

"""
    magic_formula(coefficients, slip)

정규화 견인력 f(κ)와 기울기 df/dκ를 반환한다.
"""
@inline function magic_formula(coefficients::MagicFormulaCoefficients, slip)
    stiffness = coefficients.stiffness_factor
    shape = coefficients.shape_factor
    peak = coefficients.peak_factor
    curvature = coefficients.curvature_factor
    scaled = stiffness * slip
    # φ = B κ − E (B κ − atan(B κ)), dφ/dκ = B − E (B − B / (1 + (B κ)²)).
    phase = scaled - curvature * (scaled - atan(scaled))
    phase_slope = stiffness - curvature * (stiffness - stiffness / (1 + scaled^2))
    # f = D sin(C atan φ), df/dκ = D cos(C atan φ) C / (1 + φ²) dφ/dκ.
    angle = shape * atan(phase)
    value = peak * sin(angle)
    slope = peak * cos(angle) * shape / (1 + phase^2) * phase_slope
    return value, slope
end

"""
    TireRoadInteractionMagicFormula(; radius_m=0.3, coefficients=MagicFormulaCoefficients(),
                                    velocity_threshold_m_s=0.1)

Simscape Driveline Tire-Road Interaction (Magic Formula). 포트 (A, H), 입력 u₁ = 수직 하중 N [N].
미끄럼 κ = (r Ω − V) / max(|V|, V_th)로 F_x = max(N, 0) f(κ)다. V_th [m/s]는 정지 근처의 0 나눗셈을 막는다.
"""
struct TireRoadInteractionMagicFormula <: Component
    radius_m::Float64
    coefficients::MagicFormulaCoefficients
    velocity_threshold_m_s::Float64

    function TireRoadInteractionMagicFormula(; radius_m=0.3, coefficients=MagicFormulaCoefficients(),
                                             velocity_threshold_m_s=0.1)
        radius_m = checked_positive_parameter(radius_m, :radius_m)
        velocity_threshold_m_s = checked_positive_parameter(velocity_threshold_m_s, :velocity_threshold_m_s)
        return new(radius_m, coefficients, velocity_threshold_m_s)
    end
end

port_domains(::TireRoadInteractionMagicFormula) = (MechanicalRotational, MechanicalTranslational)
component_inputs(::TireRoadInteractionMagicFormula) = 1
is_linear(::TireRoadInteractionMagicFormula) = false

"""
    tire_slip(radius_m, threshold_m_s, axle_rad_s, hub_m_s)

미끄럼 κ와 편미분 (∂κ/∂Ω, ∂κ/∂V)을 반환한다. κ = (r Ω − V) / max(|V|, V_th).
"""
@inline function tire_slip(radius_m, threshold_m_s, axle_rad_s, hub_m_s)
    slip_velocity_m_s = radius_m * axle_rad_s - hub_m_s
    if abs(hub_m_s) > threshold_m_s
        denominator_m_s = abs(hub_m_s)
        # ∂|V|/∂V = sign(V).
        denominator_slope = sign(hub_m_s)
    else
        denominator_m_s = threshold_m_s
        denominator_slope = 0.0
    end
    slip = slip_velocity_m_s / denominator_m_s
    slip_by_axle = radius_m / denominator_m_s
    slip_by_hub = -1 / denominator_m_s - slip_velocity_m_s * denominator_slope / denominator_m_s^2
    return slip, slip_by_axle, slip_by_hub
end

@inline function evaluate!(residual, jacobian, tire::TireRoadInteractionMagicFormula, view, point, mode)
    radius_m = tire.radius_m
    normal_force_N = max(input(point, view, 1), 0.0)
    slip, slip_by_axle, slip_by_hub = tire_slip(radius_m, tire.velocity_threshold_m_s,
        across(point, view, 1), across(point, view, 2))
    normalized, normalized_slope = magic_formula(tire.coefficients, slip)
    traction_N = normal_force_N * normalized
    traction_by_axle = normal_force_N * normalized_slope * slip_by_axle
    traction_by_hub = normal_force_N * normalized_slope * slip_by_hub
    add_flow!(residual, view, 1, radius_m * traction_N)
    add_flow!(residual, view, 2, -traction_N)
    axle_node = port_node(view, 1)
    hub_node = port_node(view, 2)
    add_jacobian!(jacobian, axle_node, axle_node, radius_m * traction_by_axle)
    add_jacobian!(jacobian, axle_node, hub_node, radius_m * traction_by_hub)
    add_jacobian!(jacobian, hub_node, axle_node, -traction_by_axle)
    add_jacobian!(jacobian, hub_node, hub_node, -traction_by_hub)
    return nothing
end

"""
    TireMagicFormula(; radius_m=0.3, inertia_kg_m2=1, coefficients=MagicFormulaCoefficients(),
                     velocity_threshold_m_s=0.1, initial_velocity_rad_s=0)

Simscape Driveline Tire (Magic Formula)의 합성 부품이다. 포트 (A, H), 입력 u₁ = 수직 하중 N [N].
축 A에 타이어 관성 J [kg·m²]를 달고 `TireRoadInteractionMagicFormula`로 노면 힘을 계산한다.
"""
struct TireMagicFormula <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function TireMagicFormula(; radius_m=0.3, inertia_kg_m2=1, coefficients=MagicFormulaCoefficients(),
                              velocity_threshold_m_s=0.1, initial_velocity_rad_s=0)
        inertia = Inertia(; inertia_kg_m2=inertia_kg_m2, initial_velocity_rad_s=initial_velocity_rad_s)
        interaction = TireRoadInteractionMagicFormula(; radius_m=radius_m, coefficients=coefficients,
            velocity_threshold_m_s=velocity_threshold_m_s)
        parts = Tuple{String, Component, Tuple}[("inertia", inertia, (1,)), ("road", interaction, (1, 2))]
        return new(parts)
    end
end

composite_parts(tire::TireMagicFormula) = tire.parts
composite_port_domains(::TireMagicFormula) = (MechanicalRotational, MechanicalTranslational)

"""
    TireSimple(; radius_m=0.3)

Simscape Driveline Tire (Simple)의 미끄럼 없는 굴림이다. 포트 (A, H)이고 V_H = r Ω_A를 구속한다.
내부 미지수 F [N]는 허브를 미는 견인력이며 q_H = −F, q_A = r F다 (일률 손실 없음).
"""
struct TireSimple <: Component
    radius_m::Float64

    TireSimple(; radius_m=0.3) = new(checked_positive_parameter(radius_m, :radius_m))
end

port_domains(::TireSimple) = (MechanicalRotational, MechanicalTranslational)
component_internals(::TireSimple) = 1

@inline function evaluate!(residual, jacobian, tire::TireSimple, view, point, mode)
    radius_m = tire.radius_m
    traction_N = internal(point, view, 1)
    axle_node = port_node(view, 1)
    hub_node = port_node(view, 2)
    row = view.internals[1]
    add_flow!(residual, view, 1, radius_m * traction_N)
    add_flow!(residual, view, 2, -traction_N)
    add_jacobian!(jacobian, axle_node, row, radius_m)
    add_jacobian!(jacobian, hub_node, row, -1.0)
    # 구속식 V_H − r Ω_A = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - radius_m * across(point, view, 1))
    add_jacobian!(jacobian, row, hub_node, 1.0)
    add_jacobian!(jacobian, row, axle_node, -radius_m)
    return nothing
end
