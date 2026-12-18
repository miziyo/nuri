# Driveline Limited-Slip Differential: 차동 기어와 두 출력축 사이의 미끄럼 제한 클러치를 합친다.

"""
    SlipSpeedFriction(; normal_force_N=1200, effective_radius_m=0.13, static_coefficient=0.35,
                      slip_speeds_rad_s=[0, 100, 1000], kinetic_coefficients=[0.3, 0.22, 0.19],
                      initial_state=:unlocked)

회전 포트 (B, F)의 마찰 클러치다. 수직력 N은 일정하고 운동 마찰 계수는 미끄럼 속도의 표 함수다:

    s = N r [N·m],  tK = μ_k(|ω_B − ω_F|) s,  tP = μ_s s,  tM = −μ_s s

μ_k 표는 구간 선형, 표 밖은 선형 외삽이다 (`.ssc`의 velocity 마찰 모델). μ_k는 표의 모든 점에서
0보다 크고 μ_s보다 작아야 한다. 미끄럼 모드의 토크 식 τ = ±tK는 미끄럼 속도에 비선형이다.
"""
struct SlipSpeedFriction <: FrictionClutch
    torque_scale_N_m::Float64
    static_coefficient::Float64
    kinetic_curve::TabulatedCurve
    initial_locked::Bool

    function SlipSpeedFriction(; normal_force_N=1200, effective_radius_m=0.13, static_coefficient=0.35,
                               slip_speeds_rad_s=[0.0, 100.0, 1000.0], kinetic_coefficients=[0.3, 0.22, 0.19],
                               initial_state=:unlocked)
        normal_force_N = checked_positive_parameter(normal_force_N, :normal_force_N)
        effective_radius_m = checked_positive_parameter(effective_radius_m, :effective_radius_m)
        static_coefficient = checked_positive_parameter(static_coefficient, :static_coefficient)
        if any(value -> value <= 0 || value >= static_coefficient, kinetic_coefficients)
            throw(ArgumentError("kinetic_coefficients must be in (0, static_coefficient)"))
        end
        kinetic_curve = TabulatedCurve(slip_speeds_rad_s, kinetic_coefficients; extrapolation=:linear)
        validate_clutch_initial_state(initial_state)
        return new(normal_force_N * effective_radius_m, static_coefficient, kinetic_curve,
            initial_state == :locked)
    end
end

port_domains(::SlipSpeedFriction) = (MechanicalRotational, MechanicalRotational)
clutch_initial_locked(component::SlipSpeedFriction) = component.initial_locked
is_linear(::SlipSpeedFriction) = false

# 선형 외삽이 μ_k를 0 아래로 내리지 않게 0에서 자른다.
@inline function slip_kinetic_coefficient(component::SlipSpeedFriction, slip_speed_rad_s)
    coefficient, slope = curve_value_slope(component.kinetic_curve, slip_speed_rad_s)
    if coefficient <= 0
        return 0.0, 0.0
    end
    return coefficient, slope
end

function torque_limits(component::SlipSpeedFriction, point, view)
    slip_speed_rad_s = abs(across(point, view, 1) - across(point, view, 2))
    coefficient, _ = slip_kinetic_coefficient(component, slip_speed_rad_s)
    static_limit = component.static_coefficient * component.torque_scale_N_m
    return coefficient * component.torque_scale_N_m, static_limit, -static_limit
end

@inline function evaluate!(residual, jacobian, component::SlipSpeedFriction, view, point, mode)
    invoke(evaluate!, Tuple{Any, Any, FrictionClutch, Any, Any, Any}, residual, jacobian, component, view,
        point, mode)
    if abs(mode) == 1
        # 미끄럼 식 τ ∓ tK(|ω_B − ω_F|) = 0의 편미분: 두 모드 모두 ∂/∂ω_B = tK', ∂/∂ω_F = −tK'.
        slip_speed_rad_s = abs(across(point, view, 1) - across(point, view, 2))
        _, slope = slip_kinetic_coefficient(component, slip_speed_rad_s)
        torque_slope = slope * component.torque_scale_N_m
        row = view.internals[1]
        add_jacobian!(jacobian, row, port_node(view, 1), torque_slope)
        add_jacobian!(jacobian, row, port_node(view, 2), -torque_slope)
    end
    return nothing
end

"""
    LimitedSlipDifferential(; carrier_ratio=4, driveshaft_location=:right, friction_model=:none,
                            efficiency=[0.85, 0.92], surface_count=4, effective_radius_m=0.13,
                            preload_force_N=300, static_coefficient=0.35,
                            slip_speeds_rad_s=[0, 100, 1000], kinetic_coefficients=[0.3, 0.22, 0.19],
                            initial_state=:unlocked, inertia=false, ...)

Simscape Driveline Limited-Slip Differential. 포트는 (D 구동축, S1, S2)다. `Differential`과 같은 기어
(ω_D = ± cd (ω_S1 + ω_S2) / 2)에 S1과 S2 사이의 마찰 클러치 (`SlipSpeedFriction`)를 병렬로 단다.
클러치 수직력은 일정한 N = F_preload nS [N]이고 토크 용량은 N r다 (`.ssc` 기본 1200 N × 0.13 m).
`friction_model`은 `:none`과 `:constant` (고정 효율)만 받는다. 온도 마찰 모델은 아직 없다.
관성 선택지의 매개변수는 `Differential`과 같다.
"""
struct LimitedSlipDifferential <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
end

composite_parts(assembly::LimitedSlipDifferential) = assembly.parts
composite_port_domains(::LimitedSlipDifferential) =
    (MechanicalRotational, MechanicalRotational, MechanicalRotational)

function LimitedSlipDifferential(; carrier_ratio=4, driveshaft_location=:right, friction_model=:none,
                                 efficiency=[0.85, 0.92], power_threshold_W=[0.001, 0.001],
                                 viscous_N_m_s_rad=[0, 0], surface_count=4, effective_radius_m=0.13,
                                 preload_force_N=300, static_coefficient=0.35,
                                 slip_speeds_rad_s=[0.0, 100.0, 1000.0],
                                 kinetic_coefficients=[0.3, 0.22, 0.19], initial_state=:unlocked,
                                 inertia=false, sun_inertia_kg_m2=0.001, sun_radius_m=0.01,
                                 carrier_inertia_kg_m2=0.001, planet_inertia_kg_m2=0.001, planet_mass_kg=0.001)
    if friction_model === :temperature
        throw(ArgumentError("friction_model :temperature is not supported for LimitedSlipDifferential"))
    end
    surface_count = checked_positive_parameter(surface_count, :surface_count)
    preload_force_N = checked_positive_parameter(preload_force_N, :preload_force_N)
    differential = Differential(; carrier_ratio, driveshaft_location, friction_model, efficiency,
        power_threshold_W, viscous_N_m_s_rad, inertia, sun_inertia_kg_m2, sun_radius_m, carrier_inertia_kg_m2,
        planet_inertia_kg_m2, planet_mass_kg)
    clutch = SlipSpeedFriction(; normal_force_N=preload_force_N * surface_count, effective_radius_m,
        static_coefficient, slip_speeds_rad_s, kinetic_coefficients, initial_state)
    parts = Tuple{String, Component, Tuple}[]
    append!(parts, composite_parts(differential))
    push!(parts, ("clutch", clutch, (2, 3)))
    return LimitedSlipDifferential(parts)
end
