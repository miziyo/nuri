# Driveline Generic Engine: 정규화 3차 다항식 출력 곡선과 스로틀로 엔진 토크를 낸다.

"""
    GenericEngine(; maximum_power_W=150e3, speed_at_maximum_power_rad_s=4500*2π/60,
                  maximum_speed_rad_s=6000*2π/60, stall_speed_rad_s=500*2π/60, engine_type=:spark_ignition,
                  fuel_consumption_kg_J=7.5e-8)

Simscape Driveline Generic Engine (정규화 다항식 매개변수화). 포트는 (B 크랭크축, F 엔진 몸체)다.
입력 u₁은 스로틀 T이고 [0, 1]로 자른다. 상대 속도 Ω = ω_B − ω_F [rad/s], w = Ω / Ω₀ (Ω₀ = 최대 출력 속도)로

    P(Ω) = P_max (p₁ w + p₂ w² − p₃ w³),  τ_max(Ω) = P(Ω) / Ω
    τ = T τ_max(Ω)   (Ω_stall ≤ Ω ≤ Ω_max), 그 밖은 0

이다. 계수는 불꽃 점화 `:spark_ignition` (1, 1, 1), 디젤 `:diesel` (0.6526, 1.6948, 1.3474)이다.
엔진 토크 τ는 B를 앞으로 돌린다: q_B = −τ, q_F = τ. 출력 y₁은 연료 소비율 ṁ = c_f max(τ Ω, 0) [kg/s]이다.
"""
struct GenericEngine <: Component
    maximum_power_W::Float64
    speed_at_maximum_power_rad_s::Float64
    maximum_speed_rad_s::Float64
    stall_speed_rad_s::Float64
    polynomial::NTuple{3, Float64}
    fuel_consumption_kg_J::Float64

    function GenericEngine(; maximum_power_W=150e3, speed_at_maximum_power_rad_s=4500 * 2pi / 60,
                           maximum_speed_rad_s=6000 * 2pi / 60, stall_speed_rad_s=500 * 2pi / 60,
                           engine_type=:spark_ignition, fuel_consumption_kg_J=7.5e-8)
        maximum_power_W = checked_positive_parameter(maximum_power_W, :maximum_power_W)
        speed_at_maximum_power_rad_s = checked_positive_parameter(speed_at_maximum_power_rad_s,
            :speed_at_maximum_power_rad_s)
        maximum_speed_rad_s = checked_positive_parameter(maximum_speed_rad_s, :maximum_speed_rad_s)
        stall_speed_rad_s = checked_positive_parameter(stall_speed_rad_s, :stall_speed_rad_s)
        if maximum_speed_rad_s <= stall_speed_rad_s
            throw(ArgumentError("maximum_speed_rad_s must be greater than stall_speed_rad_s"))
        end
        if engine_type == :spark_ignition
            polynomial = (1.0, 1.0, 1.0)
        elseif engine_type == :diesel
            polynomial = (0.6526, 1.6948, 1.3474)
        else
            throw(ArgumentError("engine_type must be :spark_ignition or :diesel"))
        end
        fuel_consumption_kg_J = checked_nonnegative_parameter(fuel_consumption_kg_J, :fuel_consumption_kg_J)
        return new(maximum_power_W, speed_at_maximum_power_rad_s, maximum_speed_rad_s, stall_speed_rad_s,
            polynomial, fuel_consumption_kg_J)
    end
end

port_domains(::GenericEngine) = (MechanicalRotational, MechanicalRotational)
component_inputs(::GenericEngine) = 1
component_outputs(::GenericEngine) = 1
is_linear(::GenericEngine) = false

"""
    engine_maximum_torque(engine, speed_rad_s)

전 스로틀 토크 τ_max(Ω) [N·m]와 기울기 dτ_max/dΩ를 반환한다. 운전 범위 밖은 (0, 0)이다.
"""
@inline function engine_maximum_torque(engine::GenericEngine, speed_rad_s)
    if speed_rad_s < engine.stall_speed_rad_s || speed_rad_s > engine.maximum_speed_rad_s
        return 0.0, 0.0
    end
    linear_coefficient, square_coefficient, cube_coefficient = engine.polynomial
    base_speed_rad_s = engine.speed_at_maximum_power_rad_s
    # τ_max = P/Ω = (P_max/Ω₀) (p₁ + p₂ w − p₃ w²), w = Ω/Ω₀.
    scale_N_m = engine.maximum_power_W / base_speed_rad_s
    normalized_speed = speed_rad_s / base_speed_rad_s
    torque_N_m = scale_N_m * (linear_coefficient + square_coefficient * normalized_speed -
        cube_coefficient * normalized_speed^2)
    slope = scale_N_m * (square_coefficient - 2 * cube_coefficient * normalized_speed) / base_speed_rad_s
    return torque_N_m, slope
end

# 스로틀을 [0, 1]로 자른다.
@inline engine_throttle(point, view) = clamp(input(point, view, 1), 0.0, 1.0)

@inline function evaluate!(residual, jacobian, engine::GenericEngine, view, point, mode)
    speed_rad_s = across_difference(point, view)
    throttle = engine_throttle(point, view)
    maximum_torque_N_m, slope = engine_maximum_torque(engine, speed_rad_s)
    torque_N_m = throttle * maximum_torque_N_m
    # q_B = −τ = −(T τ_max(Ω)). 위치량 편미분은 −T dτ_max/dΩ다.
    conductance = -throttle * slope
    offset = -torque_N_m - conductance * speed_rad_s
    return evaluate_dissipator!(residual, jacobian, view, point, conductance, offset)
end

@inline function component_outputs!(y, engine::GenericEngine, view, point, mode)
    speed_rad_s = across_difference(point, view)
    torque_N_m = engine_throttle(point, view) * engine_maximum_torque(engine, speed_rad_s)[1]
    y[view.outputs[1]] = engine.fuel_consumption_kg_J * max(torque_N_m * speed_rad_s, 0.0)
    return nothing
end
