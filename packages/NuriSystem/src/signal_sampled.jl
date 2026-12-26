# 일정한 간격으로 입력을 읽는 이산 상태 공간 블록과 되돌림이 있는 계전기 블록을 정의한다.

"""
    DiscreteStateSpace(A, B, C, D; sample_time_s, x0, record_current_sample=false)

tₖ = k·Ts마다 입력을 읽어 다음 표본까지 출력을 유지한다 (Ts = sample_time_s, 단위 [s]).

    y[k] = C x[k] + D u[k]
    x[k+1] = A x[k] + B u[k]

상태가 없으면 (A가 0×0) 표본을 읽어 유지하는 블록이다. 한 표본 늦추기는 A = 0, B = 1, C = 1, D = 0이다.
첫 표본은 시작 시각 0에 읽는다. 같은 시각에 표본을 읽는 블록이 이어져 있으면 앞 블록의 새 값을 쓴다.
상태 없는 표본 유지 블록에서 `record_current_sample=true`를 고르면, 기록 시각이 표본 시각과 같을 때
그 시각의 사건 직전 입력 u(tₖ)으로 D u(tₖ)를 기록한다. 실제 상태와 사건 기록은 유지한다.
"""
struct DiscreteStateSpace <: Block
    A::Matrix{Float64}
    B::Matrix{Float64}
    C::Matrix{Float64}
    D::Matrix{Float64}
    sample_time_s::Float64
    x0::Vector{Float64}
    record_current_sample::Bool

    function DiscreteStateSpace(A, B, C, D; sample_time_s, x0=zeros(size(A, 1)),
            record_current_sample=false)
        order = size(A, 1)
        inputs, outputs = size(D, 2), size(D, 1)
        if size(A) != (order, order) || size(B) != (order, inputs) || size(C) != (outputs, order) || length(x0) != order
            throw(ArgumentError("DiscreteStateSpace matrices A, B, C, D and x0 must have matching sizes"))
        end
        if inputs == 0 || outputs == 0
            throw(ArgumentError("DiscreteStateSpace needs at least one input and one output"))
        end
        if !all(matrix -> all(isfinite, matrix), (A, B, C, D, x0))
            throw(ArgumentError("DiscreteStateSpace matrices must be finite"))
        end
        if !isfinite(sample_time_s) || sample_time_s <= 0
            throw(ArgumentError("DiscreteStateSpace sample time must be positive"))
        end
        if !isa(record_current_sample, Bool)
            throw(ArgumentError("record_current_sample must be a Boolean"))
        end
        if record_current_sample && order != 0
            throw(ArgumentError("record_current_sample requires a memoryless sample and hold"))
        end
        return new(A, B, C, D, sample_time_s, x0, record_current_sample)
    end
end

mutable struct DiscreteStateSpaceMode
    sample::Int                   # 마지막으로 읽은 표본의 번호 k
    state::Vector{Float64}        # x[k]
    input::Vector{Float64}        # u[k]
    held::Vector{Float64}         # y[k]
end

n_inputs(block::DiscreteStateSpace) = size(block.D, 2)
n_outputs(block::DiscreteStateSpace) = size(block.D, 1)
# 출력은 표본을 읽을 때만 바뀐다. 걸음 안에서는 입력이 출력에 바로 닿지 않는다.
has_direct_feedthrough(::DiscreteStateSpace) = false
n_events(::DiscreteStateSpace) = 1
event_directions(::DiscreteStateSpace) = [1]
event_terminal(::DiscreteStateSpace) = [true]
checks_edges(::DiscreteStateSpace) = true

function simulation_internal_state(block::DiscreteStateSpace)
    return DiscreteStateSpaceMode(0, copy(block.x0), zeros(n_inputs(block)), block.C * block.x0)
end

function outputs!(y, block::DiscreteStateSpace, x, u, t)
    y .= block.C * block.x0
    return nothing
end

function simulation_output!(y, ::DiscreteStateSpace, x, u, t, mode, workspace)
    copyto!(y, mode.held)
    return nothing
end

function event_values!(guards, block::DiscreteStateSpace, x, u, t, mode)
    guards[1] = t - (mode.sample + 1) * block.sample_time_s
    return nothing
end

function apply_event!(x, block::DiscreteStateSpace, u, t, index, mode)
    mode.state = block.A * mode.state + block.B * mode.input
    mode.sample += 1
    read_sample!(mode, block, u)
    return nothing
end

function read_sample!(mode, block, u)
    copyto!(mode.input, u)
    mode.held = block.C * mode.state + block.D * mode.input
    return nothing
end

function start_mode!(mode, block::DiscreteStateSpace, x, u, t, x_probe, u_probe, t_probe)
    read_sample!(mode, block, u)
    return nothing
end

# 같은 시각에 표본을 읽은 앞 블록의 값이 바뀌었으면 다시 읽는다. 표본 시각의 반올림 오차만큼은 같은 시각으로 본다.
function after_events!(x, block::DiscreteStateSpace, u, t, mode)
    tolerance_s = 1e-9 * block.sample_time_s + 8 * eps(t)
    if t >= (mode.sample + 1) * block.sample_time_s - tolerance_s
        apply_event!(x, block, u, t, 1, mode)
        return true
    elseif abs(t - mode.sample * block.sample_time_s) <= tolerance_s && mode.input != u
        read_sample!(mode, block, u)
        return true
    end
    return false
end

"""
    HysteresisRelay(; on_threshold, off_threshold, on_value=1, off_value=0, initially_on=false)

되돌림이 있는 계전기. u₁이 on_threshold 이상이 되면 켜져 on_value를 내보내고, off_threshold 이하가 되면 꺼져
off_value를 내보낸다. 두 값 사이에서는 앞 상태를 지킨다. 시작 입력이 두 값 사이면 initially_on을 따른다.
"""
struct HysteresisRelay <: Block
    on_threshold::Float64
    off_threshold::Float64
    on_value::Float64
    off_value::Float64
    initially_on::Bool

    function HysteresisRelay(; on_threshold, off_threshold, on_value=1, off_value=0, initially_on=false)
        on = signal_parameter(on_threshold, "HysteresisRelay on threshold")
        off = signal_parameter(off_threshold, "HysteresisRelay off threshold")
        if on <= off
            throw(ArgumentError("HysteresisRelay on threshold must be greater than the off threshold"))
        end
        return new(on, off, signal_parameter(on_value, "HysteresisRelay on value"), signal_parameter(off_value, "HysteresisRelay off value"),
            initially_on)
    end
end

mutable struct RelayMode
    on::Bool
    start_s::Float64  # 시작 시각 [s]. 시작 시각에는 앞 상태가 없다.
end

n_inputs(::HysteresisRelay) = 1
n_outputs(::HysteresisRelay) = 1
has_direct_feedthrough(::HysteresisRelay) = false
n_events(::HysteresisRelay) = 2
event_directions(::HysteresisRelay) = [1, -1]
event_terminal(::HysteresisRelay) = [true, true]
checks_edges(::HysteresisRelay) = true
simulation_internal_state(block::HysteresisRelay) = RelayMode(block.initially_on, NaN)

function outputs!(y, block::HysteresisRelay, x, u, t)
    y[1] = block.initially_on ? block.on_value : block.off_value
    return nothing
end

function simulation_output!(y, block::HysteresisRelay, x, u, t, mode, workspace)
    y[1] = mode.on ? block.on_value : block.off_value
    return nothing
end

function event_values!(guards, block::HysteresisRelay, x, u, t, mode)
    guards[1] = u[1] - block.on_threshold
    guards[2] = u[1] - block.off_threshold
    return nothing
end

function apply_event!(x, ::HysteresisRelay, u, t, index, mode)
    mode.on = index == 1
    return nothing
end

function refresh_mode!(mode, block::HysteresisRelay, x, u, t)
    if u[1] > block.on_threshold
        mode.on = true
    elseif u[1] < block.off_threshold
        mode.on = false
    end
    return nothing
end

function start_mode!(mode, block::HysteresisRelay, x, u, t, x_probe, u_probe, t_probe)
    mode.start_s = t
    mode.on = u[1] >= block.on_threshold || (u[1] > block.off_threshold && block.initially_on)
    return nothing
end

function after_events!(x, block::HysteresisRelay, u, t, mode)
    before = mode.on
    if t == mode.start_s
        # 앞 블록이 시작 시각의 표본을 이제 읽었을 수 있다. 처음 상태부터 다시 정한다.
        start_mode!(mode, block, x, u, t, x, u, t)
    else
        refresh_mode!(mode, block, x, u, t)
    end
    return mode.on != before
end
