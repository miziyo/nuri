# Driveline Generic Engine: 정규화 3차 다항식 출력 곡선과 스로틀로 엔진 토크를 낸다.
# 공회전 제어, 한계 회전 제어, 스로틀 지연, 연료 소비 모델 네 가지, 크랭크축 관성을 고를 수 있다.

"""
    EngineSpeedController(; reference_rad_s, threshold_rad_s, time_constant_s)

엔진 속도 제어기의 스로틀 Π_c [무차원]다. 기준 속도 ω_r보다 느리면 1로, 빠르면 0으로 간다.

    dΠ_c/dt = (½ (1 − tanh(4 (Ω − ω_r) / ω_t)) − Π_c) / τ_c
"""
struct EngineSpeedController
    reference_rad_s::Float64
    threshold_rad_s::Float64
    time_constant_s::Float64

    function EngineSpeedController(; reference_rad_s, threshold_rad_s, time_constant_s)
        return new(checked_positive_parameter(reference_rad_s, :reference_rad_s),
            checked_positive_parameter(threshold_rad_s, :threshold_rad_s),
            checked_positive_parameter(time_constant_s, :time_constant_s))
    end
end

@inline function controller_rate(controller::EngineSpeedController, speed_rad_s, throttle)
    demand = 0.5 * (1 - tanh(4 * (speed_rad_s - controller.reference_rad_s) / controller.threshold_rad_s))
    return (demand - throttle) / controller.time_constant_s
end

"""
    EngineFuelTable(speeds_rad_s, loads, values)

속도 [rad/s] (행)와 부하 (열, 토크 [N·m] 또는 제동 평균 유효 압력 [Pa])의 표다. 안은 겹선형으로 잇고 밖은 끝 값을 쓴다.
"""
struct EngineFuelTable
    speeds_rad_s::Vector{Float64}
    loads::Vector{Float64}
    values::Matrix{Float64}

    function EngineFuelTable(speeds_rad_s, loads, values)
        speeds_rad_s, loads = Float64.(collect(speeds_rad_s)), Float64.(collect(loads))
        table = values isa AbstractMatrix ? Matrix{Float64}(values) : case_property_table(values, "fuel table")
        if length(speeds_rad_s) < 2 || length(loads) < 2 || size(table) != (length(speeds_rad_s), length(loads))
            throw(ArgumentError("the fuel table needs one row per speed and one column per load"))
        end
        if any(<=(0), diff(speeds_rad_s)) || any(<=(0), diff(loads)) || any(<(0), table)
            throw(ArgumentError("fuel table breakpoints must increase and its values must be nonnegative"))
        end
        return new(speeds_rad_s, loads, table)
    end
end

# 제동 연료 소비율 [kg/J]의 표를 표의 점마다 일률을 곱해 연료 소비율 [kg/s]의 표로 바꾼다. 부하는 토크의 load_per_torque배다.
function specific_fuel_rates(table::EngineFuelTable, load_per_torque)
    rates = table.values .* table.speeds_rad_s .* transpose(max.(table.loads, 0.0)) ./ load_per_torque
    return EngineFuelTable(table.speeds_rad_s, table.loads, rates)
end

@inline function table_position(breakpoints, x)
    i = clamp(searchsortedlast(breakpoints, x), 1, length(breakpoints) - 1)
    return i, clamp((x - breakpoints[i]) / (breakpoints[i + 1] - breakpoints[i]), 0.0, 1.0)
end

@inline function fuel_table_value(table::EngineFuelTable, speed_rad_s, load)
    i, s = table_position(table.speeds_rad_s, speed_rad_s)
    j, t = table_position(table.loads, load)
    values = table.values
    return (1 - s) * ((1 - t) * values[i, j] + t * values[i, j + 1]) +
        s * ((1 - t) * values[i + 1, j] + t * values[i + 1, j + 1])
end

const ENGINE_FUEL_SPEEDS_RAD_S = [1000, 2000, 3000, 4000, 5000, 6000] .* (2pi / 60)
const ENGINE_FUEL_TORQUES_N_M = [0, 80, 160, 200, 240, 320, 360, 400]
const ENGINE_FUEL_PRESSURES_PA = [0, 250e3, 500e3, 625e3, 750e3, 1000e3, 1150e3, 1250e3]

"""
    GenericEngine(; maximum_power_W=150e3, speed_at_maximum_power_rad_s=4500*2π/60,
                  maximum_speed_rad_s=6000*2π/60, stall_speed_rad_s=500*2π/60,
                  stall_threshold_rad_s=100*2π/60, engine_type=:spark_ignition,
                  throttle_lag=false, lag_time_constant_s=0.2, initial_throttle=0,
                  idle_control=false, idle_speed_rad_s=1000*2π/60, idle_time_constant_s=1,
                  idle_threshold_rad_s=2π/60, redline_control=false, redline_speed_rad_s=5000*2π/60,
                  redline_time_constant_s=1, redline_threshold_rad_s=2π/60,
                  fuel_model=:proportional, fuel_consumption_kg_J=7.5e-8, …)

Simscape Driveline Generic Engine (정규화 다항식 매개변수화). 포트는 (F 크랭크축, B 엔진 몸체)다.
입력 u₁은 스로틀이고 [0, 1]로 자른다. 상대 속도 Ω = ω_F − ω_B [rad/s], w = Ω / Ω₀ (Ω₀ = 최대 출력 속도)로

    P(Ω) = P_max (p₁ w + p₂ w² − p₃ w³),  τ_max(Ω) = P(Ω) / Ω
    τ = T τ_max(Ω) tanh(4 (Ω − Ω_stall) / Ω_th)   (Ω_stall ≤ Ω ≤ Ω_max), 그 밖은 0

이다. 계수는 불꽃 점화 `:spark_ignition` (1, 1, 1), 디젤 `:diesel` (0.6526, 1.6948, 1.3474)이다.
엔진 토크 τ는 F를 앞으로 돌린다: q_F = −τ, q_B = τ.

스로틀 T는 세 단계로 정한다. 공회전 제어를 켜면 T = max(u₁, Π_idle), 한계 회전 제어를 켜면 T = min(T, Π_redline)이고
(Π는 `EngineSpeedController`), 스로틀 지연을 켜면 dT_d/dt = (T − T_d) / τ_d의 T_d를 쓴다.

출력 y₁은 연료 소비율 ṁ [kg/s], y₂는 엔진 일률 τ Ω [W]다. 연료 모델 (`fuel_model`)은 네 가지다.

- `:proportional`: ṁ = c_f max(τ Ω, 0), c_f는 `fuel_consumption_kg_J`.
- `:off`: ṁ = 0.
- `:per_revolution`: ṁ = m_rev Ω / 2π, m_rev는 `fuel_per_revolution_kg`.
- `:speed_torque`: 속도와 토크의 연료 소비율 표 `fuel_rate_kg_s`.
- `:specific_torque`: 속도와 토크의 제동 연료 소비율 표 `specific_fuel_kg_J` b. 표의 점마다
  ṁ = b τ Ω로 바꾼 뒤 ṁ를 잇는다 (Simscape와 같다. b를 이은 뒤 곱하면 몇 % 다르다).
- `:specific_pressure`: 속도와 제동 평균 유효 압력 p = 2π n_c τ / V_d의 b 표. n_c는 사이클의 회전수 `revolutions_per_cycle`.
"""
struct GenericEngine <: Component
    maximum_power_W::Float64
    speed_at_maximum_power_rad_s::Float64
    maximum_speed_rad_s::Float64
    stall_speed_rad_s::Float64
    stall_threshold_rad_s::Float64
    polynomial::NTuple{3, Float64}
    idle_controller::Union{Nothing, EngineSpeedController}
    redline_controller::Union{Nothing, EngineSpeedController}
    lag_time_constant_s::Float64    # 0이면 지연이 없다.
    initial_throttle::Float64
    fuel_model::Symbol
    fuel_factor::Float64            # 비례 계수 [kg/J] 또는 한 바퀴의 연료 [kg/rad]
    pressure_per_torque_Pa_N_m::Float64
    fuel_table::EngineFuelTable

    function GenericEngine(; maximum_power_W=150e3, speed_at_maximum_power_rad_s=4500 * 2pi / 60,
                           maximum_speed_rad_s=6000 * 2pi / 60, stall_speed_rad_s=500 * 2pi / 60,
                           stall_threshold_rad_s=100 * 2pi / 60,
                           engine_type=:spark_ignition, throttle_lag=false, lag_time_constant_s=0.2, initial_throttle=0,
                           idle_control=false, idle_speed_rad_s=1000 * 2pi / 60, idle_time_constant_s=1,
                           idle_threshold_rad_s=2pi / 60, redline_control=false, redline_speed_rad_s=5000 * 2pi / 60,
                           redline_time_constant_s=1, redline_threshold_rad_s=2pi / 60, fuel_model=:proportional,
                           fuel_consumption_kg_J=7.5e-8, fuel_per_revolution_kg=25e-6,
                           fuel_speeds_rad_s=ENGINE_FUEL_SPEEDS_RAD_S, fuel_torques_N_m=ENGINE_FUEL_TORQUES_N_M,
                           fuel_pressures_Pa=ENGINE_FUEL_PRESSURES_PA, fuel_rate_kg_s=nothing,
                           specific_fuel_kg_J=nothing, displaced_volume_m3=400e-6, revolutions_per_cycle=2)
        maximum_power_W = checked_positive_parameter(maximum_power_W, :maximum_power_W)
        speed_at_maximum_power_rad_s = checked_positive_parameter(speed_at_maximum_power_rad_s,
            :speed_at_maximum_power_rad_s)
        maximum_speed_rad_s = checked_positive_parameter(maximum_speed_rad_s, :maximum_speed_rad_s)
        stall_speed_rad_s = checked_positive_parameter(stall_speed_rad_s, :stall_speed_rad_s)
        stall_threshold_rad_s = checked_positive_parameter(stall_threshold_rad_s, :stall_threshold_rad_s)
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
        lag = throttle_lag ? checked_positive_parameter(lag_time_constant_s, :lag_time_constant_s) : 0.0
        initial_throttle = finite_mechanical_parameter(initial_throttle, :initial_throttle)
        idle = idle_control ? EngineSpeedController(; reference_rad_s=idle_speed_rad_s,
            threshold_rad_s=idle_threshold_rad_s, time_constant_s=idle_time_constant_s) : nothing
        redline = redline_control ? EngineSpeedController(; reference_rad_s=redline_speed_rad_s,
            threshold_rad_s=redline_threshold_rad_s, time_constant_s=redline_time_constant_s) : nothing
        pressure_per_torque = 2pi * checked_positive_parameter(revolutions_per_cycle, :revolutions_per_cycle) /
            checked_positive_parameter(displaced_volume_m3, :displaced_volume_m3)
        # 표를 쓰지 않는 모델은 0인 표를 갖는다.
        table = EngineFuelTable([0, 1], [0, 1], zeros(2, 2))
        factor = 0.0
        if fuel_model == :proportional
            factor = checked_nonnegative_parameter(fuel_consumption_kg_J, :fuel_consumption_kg_J)
        elseif fuel_model == :per_revolution
            factor = checked_nonnegative_parameter(fuel_per_revolution_kg, :fuel_per_revolution_kg) / 2pi
        elseif fuel_model == :speed_torque
            table = EngineFuelTable(fuel_speeds_rad_s, fuel_torques_N_m, required_fuel_table(fuel_rate_kg_s, "fuel_rate_kg_s"))
        elseif fuel_model == :specific_torque
            table = specific_fuel_rates(EngineFuelTable(fuel_speeds_rad_s, fuel_torques_N_m,
                required_fuel_table(specific_fuel_kg_J, "specific_fuel_kg_J")), 1.0)
        elseif fuel_model == :specific_pressure
            table = specific_fuel_rates(EngineFuelTable(fuel_speeds_rad_s, fuel_pressures_Pa,
                required_fuel_table(specific_fuel_kg_J, "specific_fuel_kg_J")), pressure_per_torque)
        elseif fuel_model != :off
            throw(ArgumentError("fuel_model must be :proportional, :off, :per_revolution, :speed_torque, :specific_torque or :specific_pressure"))
        end
        return new(maximum_power_W, speed_at_maximum_power_rad_s, maximum_speed_rad_s, stall_speed_rad_s,
            stall_threshold_rad_s, polynomial,
            idle, redline, lag, initial_throttle, fuel_model, factor, pressure_per_torque, table)
    end
end

function required_fuel_table(table, name)
    if isnothing(table)
        throw(ArgumentError("this fuel_model needs $name"))
    end
    return table
end

port_domains(::GenericEngine) = (MechanicalRotational, MechanicalRotational)
component_inputs(::GenericEngine) = 1
component_outputs(::GenericEngine) = 2
is_linear(::GenericEngine) = false

# 상태의 차례: 공회전 제어기, 한계 회전 제어기, 지연 스로틀. 켠 것만 있다.
component_states(engine::GenericEngine) = length(initial_states(engine))
function initial_states(engine::GenericEngine)
    states = Float64[]
    if !isnothing(engine.idle_controller)
        push!(states, 0.0)
    end
    if !isnothing(engine.redline_controller)
        push!(states, 1.0)
    end
    if engine.lag_time_constant_s > 0
        push!(states, engine.initial_throttle)
    end
    return states
end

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
    # 최저 속도 가까이에서는 토크가 tanh로 0까지 준다.
    share = tanh(4 * (speed_rad_s - engine.stall_speed_rad_s) / engine.stall_threshold_rad_s)
    share_slope = 4 * (1 - share^2) / engine.stall_threshold_rad_s
    return share * torque_N_m, share * slope + share_slope * torque_N_m
end

# 제어기까지 지난 스로틀. 입력은 [0, 1]로 자른다.
@inline function controlled_throttle(engine::GenericEngine, point, view)
    throttle = clamp(input(point, view, 1), 0.0, 1.0)
    index = 0
    if !isnothing(engine.idle_controller)
        index += 1
        throttle = max(throttle, state(point, view, index))
    end
    if !isnothing(engine.redline_controller)
        throttle = min(throttle, state(point, view, index + 1))
    end
    return throttle
end

@inline function engine_throttle(engine::GenericEngine, point, view)
    if engine.lag_time_constant_s > 0
        return state(point, view, length(view.states))
    end
    return controlled_throttle(engine, point, view)
end

@inline function evaluate!(residual, jacobian, engine::GenericEngine, view, point, mode)
    speed_rad_s = across_difference(point, view)
    throttle = engine_throttle(engine, point, view)
    maximum_torque_N_m, slope = engine_maximum_torque(engine, speed_rad_s)
    torque_N_m = throttle * maximum_torque_N_m
    # q_B = −τ = −(T τ_max(Ω)). 위치량 편미분은 −T dτ_max/dΩ다.
    conductance = -throttle * slope
    offset = -torque_N_m - conductance * speed_rad_s
    return evaluate_dissipator!(residual, jacobian, view, point, conductance, offset)
end

@inline function state_derivatives!(dx, engine::GenericEngine, view, point, mode)
    speed_rad_s = across_difference(point, view)
    index = 0
    for controller in (engine.idle_controller, engine.redline_controller)
        if !isnothing(controller)
            index += 1
            dx[view.states[index]] = controller_rate(controller, speed_rad_s, state(point, view, index))
        end
    end
    if engine.lag_time_constant_s > 0
        index += 1
        dx[view.states[index]] = (controlled_throttle(engine, point, view) - state(point, view, index)) /
            engine.lag_time_constant_s
    end
    return nothing
end

"엔진의 연료 소비율 [kg/s]."
@inline function engine_fuel_rate(engine::GenericEngine, speed_rad_s, torque_N_m)
    power_W = max(torque_N_m * speed_rad_s, 0.0)
    if engine.fuel_model === :proportional
        return engine.fuel_factor * power_W
    elseif engine.fuel_model === :per_revolution
        return engine.fuel_factor * max(speed_rad_s, 0.0)
    elseif engine.fuel_model in (:speed_torque, :specific_torque)
        return fuel_table_value(engine.fuel_table, speed_rad_s, torque_N_m)
    elseif engine.fuel_model === :specific_pressure
        pressure_Pa = engine.pressure_per_torque_Pa_N_m * torque_N_m
        return fuel_table_value(engine.fuel_table, speed_rad_s, pressure_Pa)
    end
    return 0.0
end

@inline function component_outputs!(y, engine::GenericEngine, view, point, mode)
    speed_rad_s = across_difference(point, view)
    torque_N_m = engine_throttle(engine, point, view) * engine_maximum_torque(engine, speed_rad_s)[1]
    y[view.outputs[1]] = engine_fuel_rate(engine, speed_rad_s, torque_N_m)
    y[view.outputs[2]] = torque_N_m * speed_rad_s
    return nothing
end

"""
    GenericEngineWithInertia(engine; inertia_kg_m2=0.2, initial_velocity_rad_s=800*2π/60)

크랭크축 관성 J를 단 `GenericEngine`이다. 포트와 신호는 엔진과 같다 (F 크랭크축, B 엔진 몸체).
"""
struct GenericEngineWithInertia <: CompositeComponent
    engine::GenericEngine
    shaft::Inertia

    function GenericEngineWithInertia(engine; inertia_kg_m2=0.2, initial_velocity_rad_s=800 * 2pi / 60)
        return new(engine, Inertia(; inertia_kg_m2, initial_velocity_rad_s))
    end
end

composite_parts(assembly::GenericEngineWithInertia) = [("engine", assembly.engine, (1, 2)), ("inertia", assembly.shaft, (1,))]
composite_port_domains(::GenericEngineWithInertia) = (MechanicalRotational, MechanicalRotational)

# 케이스의 값으로 엔진을 만든다. 관성을 켜면 합성 부품이 된다.
function generic_engine_from_case(; inertia=false, inertia_kg_m2=0.2, initial_velocity_rad_s=800 * 2pi / 60, keywords...)
    engine = GenericEngine(; keywords...)
    return inertia ? GenericEngineWithInertia(engine; inertia_kg_m2, initial_velocity_rad_s) : engine
end
