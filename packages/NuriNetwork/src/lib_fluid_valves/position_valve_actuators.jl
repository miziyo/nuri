# 2-Position, 3-Position Valve Actuator (H), Multiposition Valve Actuator:
# 켜고 끄는 신호로 정해진 시간 동안 움직이는 밸브 작동기.
# 포트가 없는 신호 블록이라 NuriSystem.Block으로 만든다 (사건에서 상태를 다시 맞춰야 하기 때문이다).
# 움직임 식은 Simscape R2026a 수치로 확인했다 (docs/reports/409-hydraulic-valve-extras.md).

"""
    PositionValveActuator(; channel_count=1, valve_stroke_m=0.01, switch_on_time_s=0.1, switch_off_time_s=0.1,
        nominal_signal=24, initial_extended=false, orientation=:positive, moves_on_initial_input=false,
        sequential=false)

입력 신호가 정격 신호의 50%를 지날 때 움직이는 밸브 작동기. 입력마다 운동 x_k (0 ↔ x_s)를 두고
출력은 x = o x₁ (입력 1개) 또는 x = o (x_A − x_B) (입력 A, B)다. o = ±1은 방향이다.

운동 하나 (켜면 목표 x_T = x_s, t_sw = t_on; 끄면 x_T = 0, t_sw = t_off). 거리 D = |x_T − x₀|,
시간 T = t_sw D/x_s, T₃ = T/3, τ = t − t₀:

    τ < T₃:         x_k = x₀ (멈춤)
    T₃ ≤ τ < 2T₃:   x_k = x₀ + σ D/3 ((τ − T₃)/T₃)²
    2T₃ ≤ τ < T:    x_k = x₀ + σ (D/3 + 2D/3 (τ − 2T₃)/T₃)
    τ ≥ T:          x_k = x_T

σ = sign(x_T − x₀)다. 움직임 도중에 바뀌면 그때 위치 x₀에서 새로 시작한다 (거리 비례 시간).

- `moves_on_initial_input = false` (Hydraulics 블록): 시작할 때 이미 켜진 입력은 움직임을 만들지 않는다.
  `true` (Multiposition Valve Actuator): t = 0에 켬으로 바뀐 것처럼 움직인다.
- `sequential = false` (3-Position Valve Actuator): 두 운동은 서로 기다리지 않는다.
  `true` (Multiposition 3위치): 한 운동을 켤 때 다른 운동이 0으로 돌아가는 중이면 그 운동이 0에 닿는 시각에
  시작한다 (t₀ = 그 시각).

검사: x_s, t_on, t_off, 정격 신호 > 0.
"""
struct PositionValveActuator <: NuriSystem.Block
    channel_count::Int
    valve_stroke_m::Float64
    switch_on_time_s::Float64
    switch_off_time_s::Float64
    threshold::Float64
    initial_extended::Bool
    orientation::Float64
    moves_on_initial_input::Bool
    sequential::Bool
end

function PositionValveActuator(; channel_count=1, valve_stroke_m=0.01, switch_on_time_s=0.1,
        switch_off_time_s=0.1, nominal_signal=24, initial_extended=false, orientation=:positive,
        moves_on_initial_input=false, sequential=false)
    if channel_count != 1 && channel_count != 2
        throw(ArgumentError("channel_count must be 1 or 2"))
    end
    valve_stroke_m = positive_valve_parameter(valve_stroke_m, :valve_stroke_m)
    switch_on_time_s = positive_valve_parameter(switch_on_time_s, :switch_on_time_s)
    switch_off_time_s = positive_valve_parameter(switch_off_time_s, :switch_off_time_s)
    nominal_signal = positive_valve_parameter(nominal_signal, :nominal_signal)
    initial_extended = liquid_flag(initial_extended, :initial_extended)
    if initial_extended && channel_count == 2
        throw(ArgumentError("a three-position actuator starts at the neutral position"))
    end
    sign = orientation_sign(orientation)
    moves_on_initial_input = liquid_flag(moves_on_initial_input, :moves_on_initial_input)
    sequential = liquid_flag(sequential, :sequential)
    return PositionValveActuator(channel_count, valve_stroke_m, switch_on_time_s, switch_off_time_s,
        nominal_signal / 2, initial_extended, sign, moves_on_initial_input, sequential)
end

"""
    TwoPositionValveActuator(; valve_stroke_m=0.01, switch_on_time_s=0.1, switch_off_time_s=0.1, nominal_signal=24,
        initial_extended=false, orientation=:positive)

2-Position Valve Actuator (H). `PositionValveActuator`의 입력 1개 판이다.
"""
TwoPositionValveActuator(; keywords...) = PositionValveActuator(; channel_count=1, keywords...)

"""
    ThreePositionValveActuator(; valve_stroke_m=0.01, switch_on_time_s=0.1, switch_off_time_s=0.1,
        nominal_signal=24, orientation=:positive)

3-Position Valve Actuator (H). 입력 A, B이고 x = x_A − x_B다. A를 끄고 B를 켜면 두 운동이 함께 진행된다
(가운데에서 기다리지 않는다). A와 B를 함께 켜면 x = 0이다.
"""
ThreePositionValveActuator(; keywords...) = PositionValveActuator(; channel_count=2, keywords...)

"""
    MultipositionValveActuator(; position_count=2, valve_stroke_m=0.01, switch_on_time_s=0.1,
        switch_off_time_s=0.1, nominal_signal=24, initial_extended=false, orientation=:positive)

Multiposition Valve Actuator. 시작할 때 켜진 입력에도 움직인다. 3위치는 반대쪽 운동이 중립에 닿은 뒤 시작한다
(`PositionValveActuator`의 `sequential`).
"""
function MultipositionValveActuator(; position_count=2, keywords...)
    if position_count != 2 && position_count != 3
        throw(ArgumentError("position_count must be 2 or 3"))
    end
    channel_count = position_count - 1
    sequential = position_count == 3
    return PositionValveActuator(; channel_count, moves_on_initial_input=true, sequential, keywords...)
end

# 운동 k의 상태: [시작 위치 x₀, 목표 x_T, 시작 시각 t₀, 움직임 시간 T, 켬 표시 (0/1)].
const ACTUATOR_CHANNEL_STATES = 5

"""
    channel_offset(k)

운동 k의 상태가 시작하기 바로 앞 번호다.
"""
channel_offset(k) = (k - 1) * ACTUATOR_CHANNEL_STATES

NuriSystem.n_inputs(block::PositionValveActuator) = block.channel_count
NuriSystem.n_outputs(::PositionValveActuator) = 1
NuriSystem.n_states(block::PositionValveActuator) = ACTUATOR_CHANNEL_STATES * block.channel_count
NuriSystem.has_direct_feedthrough(::PositionValveActuator) = false
NuriSystem.n_events(block::PositionValveActuator) = block.channel_count
NuriSystem.event_directions(block::PositionValveActuator) = zeros(Int, block.channel_count)
NuriSystem.event_terminal(block::PositionValveActuator) = fill(true, block.channel_count)
NuriSystem.initializes_from_inputs(::PositionValveActuator) = true
NuriSystem.checks_edges(::PositionValveActuator) = true

function NuriSystem.initial_state(block::PositionValveActuator)
    position_m = block.initial_extended ? block.valve_stroke_m : 0.0
    flag = block.initial_extended ? 1.0 : 0.0
    channel = [position_m, position_m, 0.0, 0.0, flag]
    return repeat(channel, block.channel_count)
end

function NuriSystem.initialize_state!(x, block::PositionValveActuator, u, t)
    for k in 1:block.channel_count
        switched_on = u[k] > block.threshold
        if block.moves_on_initial_input
            # 켜진 입력은 t에 켬으로 바뀐 것처럼 움직이기 시작한다.
            flag_on = x[channel_offset(k) + 5] > 0.5
            if switched_on != flag_on
                switch_channel!(x, block, k, t)
            end
        else
            # 켜진 입력은 켬으로 적어 두되 움직이지 않는다.
            x[channel_offset(k) + 5] = switched_on ? 1.0 : 0.0
        end
    end
    return nothing
end

"""
    channel_position(x, offset, t)

운동 상태 x[offset + 1:offset + 5] = [x₀, x_T, t₀, T, 켬]으로 시각 t의 위치 [m]를 반환한다
(멈춤, 2차, 직선 세 구간). t < t₀이면 x₀다.
"""
function channel_position(x, offset, t)
    start_m = x[offset + 1]
    target_m = x[offset + 2]
    duration_s = x[offset + 4]
    elapsed_s = t - x[offset + 3]
    if duration_s <= 0 || elapsed_s >= duration_s
        return target_m
    end
    third_s = duration_s / 3
    distance_m = target_m - start_m
    if elapsed_s < third_s
        return start_m
    end
    if elapsed_s < 2 * third_s
        return start_m + distance_m / 3 * ((elapsed_s - third_s) / third_s)^2
    end
    return start_m + distance_m / 3 + 2 * distance_m / 3 * (elapsed_s - 2 * third_s) / third_s
end

"""
    switch_channel!(x, block, k, t)

운동 k의 켬 표시를 뒤집고, 시각 t의 위치에서 새 목표로 움직임을 시작한다 (T = t_sw D/x_s).
차례 방식에서 켤 때 다른 운동이 0으로 돌아가는 중이면 그 끝 시각에 시작한다.
"""
function switch_channel!(x, block::PositionValveActuator, k, t)
    offset = channel_offset(k)
    position_m = channel_position(x, offset, t)
    switched_on = x[offset + 5] < 0.5
    target_m = switched_on ? block.valve_stroke_m : 0.0
    switch_time_s = switched_on ? block.switch_on_time_s : block.switch_off_time_s
    start_s = t
    if block.sequential && switched_on
        other = channel_offset(3 - k)
        other_end_s = x[other + 3] + x[other + 4]
        if x[other + 2] == 0 && other_end_s > t
            start_s = other_end_s
        end
    end
    x[offset + 1] = position_m
    x[offset + 2] = target_m
    x[offset + 3] = start_s
    x[offset + 4] = switch_time_s * abs(target_m - position_m) / block.valve_stroke_m
    x[offset + 5] = switched_on ? 1.0 : 0.0
    return nothing
end

function NuriSystem.outputs!(y, block::PositionValveActuator, x, u, t)
    position_m = channel_position(x, 0, t)
    if block.channel_count == 2
        position_m -= channel_position(x, ACTUATOR_CHANNEL_STATES, t)
    end
    y[1] = block.orientation * position_m
    return nothing
end

function NuriSystem.derivatives!(dx, ::PositionValveActuator, x, u, t)
    fill!(dx, 0.0)
    return nothing
end

function NuriSystem.event_values!(g, block::PositionValveActuator, x, u, t, mode)
    for k in 1:block.channel_count
        g[k] = u[k] - block.threshold
    end
    return nothing
end

function NuriSystem.apply_event!(x, block::PositionValveActuator, u, t, index, mode)
    return switch_channel!(x, block, index, t)
end

# 다른 블록의 사건 (예: 계단)으로 입력이 문턱을 한 번에 넘으면 감시 함수는 0을 지나지 않는다.
# 사건 뒤 입력과 켬 표시를 비교해 다르면 같은 바뀜을 적용한다.
function NuriSystem.after_events!(x, block::PositionValveActuator, u, t, internal_state)
    changed = false
    for k in 1:block.channel_count
        switched_on = u[k] > block.threshold
        switched_off = u[k] < block.threshold
        flag_on = x[channel_offset(k) + 5] > 0.5
        if switched_on && !flag_on
            switch_channel!(x, block, k, t)
            changed = true
        end
        if switched_off && flag_on
            switch_channel!(x, block, k, t)
            changed = true
        end
    end
    return changed
end
