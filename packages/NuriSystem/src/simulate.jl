# 블록 출력을 계산하고 상태를 적분하여 궤적을 기록한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    SimulationResult(t, outputs, names, events=SimulationEvent[])

시각별 모든 블록의 출력 궤적을 보관한다.

    outputs[name][:,n] = y_name(t[n])

# 인자
- `t`: 시각 벡터 [s].
- `outputs`: 블록별 SI 단위의 출력 행렬을 담은 사전.
- `names`: 블록 이름의 등록 순서.
- `events`: 사건 시각과 사건 전 출력 기록.
"""
struct SimulationResult
    t::Vector{Float64}
    outputs::Dict{String, Matrix{Float64}}
    names::Vector{String}
    events::Vector{SimulationEvent}
end

function SimulationResult(t, outputs, names)
    return SimulationResult(t, outputs, names, SimulationEvent[])
end

# 기록값과 블록 순서가 같으면 독립 실행으로 만든 결과도 같은 궤적이다.
function Base.:(==)(left::SimulationResult, right::SimulationResult)
    return left.t == right.t && left.outputs == right.outputs &&
        left.names == right.names && left.events == right.events
end

# Julia는 a == b이면 hash(a) == hash(b)를 요구한다. 같은 필드로 해시를 만든다.
function Base.hash(result::SimulationResult, seed::UInt)
    return hash(result.events, hash(result.names, hash(result.outputs, hash(result.t, seed))))
end

"""
    event_times(result::SimulationResult, block; index=1)

블록의 감시 함수 gᵢ = 0에 대응하는 사건 시각 tᵢ [s]를 시간순으로 반환한다.
"""
function event_times(result::SimulationResult, block; index=1)
    if !haskey(result.outputs, block)
        throw(ArgumentError("unknown block $block"))
    end
    return Float64[event.time_s for event in result.events if event.block == block && event.index == index]
end

"""
    event_signal(result::SimulationResult, block, name; index=1, port=1)

블록의 감시 함수 gᵢ = 0이 교차한 시각마다 `name:port`의 사건 전 출력
y(tᵢ⁻)를 반환한다. 값은 해당 신호의 SI 단위를 쓴다.
"""
function event_signal(result::SimulationResult, block, name; index=1, port=1)
    if !haskey(result.outputs, block)
        throw(ArgumentError("unknown block $block"))
    end
    if !haskey(result.outputs, name)
        throw(ArgumentError("unknown block $name"))
    end
    if !isa(port, Integer) || port < 1 || port > size(result.outputs[name], 1)
        throw(ArgumentError("invalid output port $name:$port"))
    end
    return Float64[event.outputs[name][port] for event in result.events if event.block == block && event.index == index]
end

"""
    signal(result::SimulationResult, name, port=1)

선택한 출력 포트의 전체 시간 궤적을 복사하여 반환한다.

    trajectory[n] = result.outputs[name][port,n]

# 인자
- `result`: 출력 궤적을 보관한 시뮬레이션 결과.
- `name`: 블록 이름.
- `port`: 1부터 시작하는 정수 출력 포트. 기본값은 1이다.

반환 벡터는 해당 신호의 SI 단위를 사용한다.
블록이 없거나 포트가 범위를 벗어나면 `ArgumentError`를 던진다.
"""
function signal(result::SimulationResult, name, port=1)
    if !haskey(result.outputs, name)
        throw(ArgumentError("unknown block $name"))
    end
    y = result.outputs[name]
    if isnan(port) || port < 1 || port > size(y, 1)
        throw(ArgumentError("invalid output port $name:$port"))
    end
    return vec(copy(y[port, :]))
end

function inputs!(input_sources, y, u, block_index)
    for (port, (source_index, source_port)) in enumerate(input_sources[block_index])
        u[block_index][port] = y[source_index][source_port]
    end
end

struct SystemRHS{KernelGroups}
    system::BlockSystem
    groups::Vector{Union{Int, AlgebraicLoop, StateOutputs}}
    rhs_groups::Vector{Union{Int, AlgebraicLoop, StateOutputs}}
    ranges::Vector{UnitRange{Int}}
    input_sources::Vector{Vector{Tuple{Int, Int}}}
    y::Vector{Vector{Float64}}
    u::Vector{Vector{Float64}}
    internal_states::Vector{Any}
    workspaces::Vector{Any}
    kernel_groups::KernelGroups
    all_steps::Vector{Tuple{Int, Int}}
    rhs_steps::Vector{Tuple{Int, Int}}
    derivative_steps::Vector{Tuple{Int, Int}}
end

function evaluate_all_outputs!(context::SystemRHS, state, t)
    # 기록과 이벤트 처리에는 소비자가 없는 포트의 출력도 필요하다.
    run_steps!(kernel_output!, context, context.all_steps, state, t, nothing)
    return nothing
end

function (context::SystemRHS)(state, t)
    dx = zeros(length(state))
    context(dx, state, t)
    return dx
end

function (context::SystemRHS)(dx, state, t)
    # 미분은 입력만 읽고, 각 입력은 연결된 출력만 읽으므로 그 출력의 묶음만 평가한다.
    # RK의 각 단계는 서로 다른 상태·시각을 쓰므로 단계마다 출력을 다시 평가한다.
    run_steps!(kernel_output!, context, context.rhs_steps, state, t, nothing)
    # 미분 저장소를 초기화하고 각 상태 구간의 우변을 블록 번호 순으로 채운다.
    fill!(dx, 0.0)
    run_steps!(kernel_derivatives!, context, context.derivative_steps, state, t, dx)
    return nothing
end

function NuriODE.start_linearization!(context::SystemRHS)
    for (block, internal_state) in zip(context.system.blocks, context.internal_states)
        start_block_linearization!(internal_state, block)
    end
    return nothing
end

NuriODE.finish_linearization!(context::SystemRHS) = foreach(finish_block_linearization!, context.internal_states)

group_has_consumer(i::Int, has_consumer) = has_consumer[i]
group_has_consumer(::StateOutputs, has_consumer) = true
group_has_consumer(loop::AlgebraicLoop, has_consumer) = any(i -> has_consumer[i], loop.blocks)

function prepare_simulation(system)
    # 단일 블록 번호와 루프의 포트 목록을 한 번 준비해 모든 시간 단계에서 사용한다.
    groups = Union{Int, AlgebraicLoop, StateOutputs}[]
    for group in evaluation_groups(system)
        if is_algebraic_loop(system, group)
            append!(groups, split_loop(system, group))
        else
            push!(groups, only(group))
        end
    end
    input_sources = Vector{Tuple{Int, Int}}[]
    has_consumer = falses(length(system.blocks))
    for (i, block) in enumerate(system.blocks)
        sources = Tuple{Int, Int}[]
        # 블록 함수의 반환형을 지역 변수에 정해 반복문을 정적으로 컴파일한다.
        input_count::Int = n_inputs(block)
        for port in 1:input_count
            source = system.connections[(i, port)]
            push!(sources, source)
            has_consumer[first(source)] = true
        end
        push!(input_sources, sources)
    end
    rhs_groups = filter(group -> group_has_consumer(group, has_consumer), groups)

    # 모델 교환 상태만 중앙 적분기에 모은다. 연동 해석 블록의 구간은 비어 있다.
    ranges = UnitRange{Int}[]
    x = Float64[]
    for block in system.blocks
        start = length(x) + 1
        state = initial_state(block)
        if length(state) != n_states(block)
            throw(ArgumentError("initial_state length must equal n_states"))
        end
        append!(x, state)
        push!(ranges, start:length(x))
    end
    # 포트와 작업 공간은 이 시뮬레이션의 우변 계산과 출력 기록에서만 공유한다.
    y = [zeros(n_outputs(block)) for block in system.blocks]
    u = [zeros(n_inputs(block)) for block in system.blocks]
    internal_states = Any[simulation_internal_state(block) for block in system.blocks]
    workspaces = Any[simulation_workspace(block) for block in system.blocks]
    # 커널 묶음과 평가 순서는 준비할 때 한 번 만들고 시간 단계마다 재사용한다.
    kernel_groups, all_steps, rhs_steps, derivative_steps =
        build_kernel_groups(system.blocks, groups, rhs_groups, ranges, internal_states, workspaces)
    rhs = SystemRHS(system, groups, rhs_groups, ranges, input_sources, y, u, internal_states, workspaces,
        kernel_groups, all_steps, rhs_steps, derivative_steps)
    return rhs, x
end

# 사건 처리 직전의 걸음 끝과 출력 시각이 겹칠 때만 검사한다.
record_boundary_modes!(changes, block, mode, rhs, state, i, t) = changes

# 삼각 함수가 0을 지나는 표본은 사건 전후가 한두 칸 차이다. 입력의 실제 부호와
# 사건 모드가 다른 경우에만 출력용 상태를 저장한다. 각도 단위는 rad이다.
function recorded_phase_sign(rhs, index)
    source, port = only(rhs.input_sources[index])
    source_block = rhs.system.blocks[source]
    if !isa(source_block, MathFunction) || source_block.choice ∉ (:sin, :cos)
        return nothing
    end
    value = rhs.y[source][port]
    if !isfinite(value) || iszero(value)
        return nothing
    end
    origin, channel = only(rhs.input_sources[source])
    phase_rad = rhs.y[origin][channel]
    if !isfinite(phase_rad) || abs(value) > min(8eps(phase_rad), sqrt(eps(Float64)))
        return nothing
    end
    return Int(sign(value))
end

# 부호에 상하한을 씌운 펄스도 기록 시각에 같은 값을 써야 한다.
function phase_sign_changes(previous, rhs, index, mode)
    next = recorded_phase_sign(rhs, index)
    if isnothing(next) || next == mode.region
        return previous
    end
    if isnothing(previous)
        previous = Tuple{SignalMode{Int}, Int, Int}[]
    end
    push!(previous, (mode, mode.region, next))
    for i in eachindex(rhs.system.blocks)
        block = rhs.system.blocks[i]
        if !isa(block, Saturation) || !block.zero_crossing || first(only(rhs.input_sources[i])) != index
            continue
        end
        limit = rhs.internal_states[i]
        if !within_bounded_region(block, limit.region, next)
            push!(previous, (limit, limit.region, bounded_region(block, next)))
        end
    end
    return previous
end

# 표본 시각과 출력 기록이 겹치면 표본 유지 블록은 새 값을 기록할 수 있다.
# 사건 함수는 변경 전 값을 써야 하므로 기록이 끝나면 임시 출력만 되돌린다.
function record_dense_sample!(recorded, rhs, state, t, record_index, boundary=false)
    previous = nothing
    changed_modes = nothing
    phase_modes = nothing
    for internal_state in rhs.internal_states
        save_recording_state!(internal_state)
    end
    try
        evaluate_all_outputs!(rhs, state, t)
        for i in eachindex(rhs.internal_states)
            mode = rhs.internal_states[i]
            if isa(mode, SignalMode{Int}) && isa(rhs.system.blocks[i], Sign)
                phase_modes = phase_sign_changes(phase_modes, rhs, i, mode)
            end
            if !isa(mode, DiscreteStateSpaceMode)
                if boundary
                    block = rhs.system.blocks[i]
                    changed_modes = record_boundary_modes!(changed_modes, block, mode, rhs, state, i, t)
                end
                continue
            end
            block = rhs.system.blocks[i]::DiscreteStateSpace
            if !block.record_current_sample
                continue
            end
            next_s = (mode.sample + 1) * block.sample_time_s
            if abs(t - next_s) > 8 * eps(max(t, next_s))
                continue
            end
            if isnothing(previous)
                previous = Tuple{DiscreteStateSpaceMode, Vector{Float64}}[]
            end
            # 같은 시각의 입력을 한꺼번에 읽는다. 실제 표본 번호나 다음 상태는 바꾸지 않는다.
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            push!(previous, (mode, mode.held))
            mode.held = block.D * rhs.u[i]
        end
        if !isnothing(phase_modes)
            for (mode, _, temporary) in phase_modes
                mode.region = temporary
            end
        end
        if !isnothing(previous) || !isnothing(changed_modes) || !isnothing(phase_modes)
            evaluate_all_outputs!(rhs, state, t)
        end
        for i in eachindex(rhs.system.blocks)
            recorded[rhs.system.names[i]][:, record_index] = rhs.y[i]
        end
    finally
        if !isnothing(phase_modes)
            for (mode, region, _) in phase_modes
                mode.region = region
            end
        end
        if !isnothing(changed_modes)
            for (modes, index, value) in changed_modes
                modes[index] = value
            end
        end
        if !isnothing(previous)
            for (mode, values) in previous
                mode.held = values
            end
        end
        for internal_state in rhs.internal_states
            restore_recording_state!(internal_state)
        end
    end
    return nothing
end

function initialize_from_inputs!(rhs, state, t, event_ranges=())
    blocks = rhs.system.blocks
    if !any(initializes_from_inputs, blocks)
        return nothing
    end
    # 두 번째 순회에서 뒤쪽 블록이 바꾼 초기 출력을 앞쪽 블록에도 반영한다.
    for pass in 1:2
        if !isempty(event_ranges)
            # Switch 같은 사건 블록이 시작 입력에 해당하는 출력을 내도록 모드를 갱신한다.
            refresh_event_modes!(rhs, event_ranges, state, t)
        end
        for (i, block) in enumerate(blocks)
            if initializes_from_inputs(block)
                evaluate_all_outputs!(rhs, state, t)
                inputs!(rhs.input_sources, rhs.y, rhs.u, i)
                initialize_state!(view(state, rhs.ranges[i]), block, rhs.u[i], t)
            end
        end
    end
    return nothing
end

# 기록 격자의 0.15초와 반복식 0.1 + 0.05초처럼 같은 시각이 다르게 반올림될 수 있다.
# 적분과 사건 전후의 모드는 그대로 두고, 기록 시각이 계산된 경계와 겹칠 때만 오른쪽 구간을 쓴다.
recording_index(block::IndexedSignalSource, t) = signal_index(block, t)

function recording_index(block::RepeatingSequence, t)
    index = signal_index(block, t)
    if index < 0
        return index
    end
    next_s = indexed_start_s(block, index + 1)
    difference_s = next_s - t
    if difference_s <= 0 || difference_s > 4 * eps(max(abs(t), abs(next_s)))
        return index
    end
    # 아주 좁은 펄스 전체를 다음 구간으로 넘기지 않는다.
    count = length(block.durations_s)
    left_s = block.durations_s[mod1(index + 1, count)]
    right_s = block.durations_s[mod1(index + 2, count)]
    if difference_s >= min(left_s, right_s) / 4
        return index
    end
    return index + 1
end

function record_indexed_sample!(recorded, rhs, state, t, record_index, indexed_sources, boundary=false)
    # 근이 몇 ulp 뒤에 잡히거나 고정 격자에서 사건이 대기 중이어도 원천은
    # 기록 시각의 구간을 쓴다. 적분과 사건 전 출력에 쓰는 모드는 복원한다.
    previous_indices = nothing
    try
        for i in indexed_sources
            mode = rhs.internal_states[i]
            index = recording_index(rhs.system.blocks[i], t)
            if index != mode.index
                if isnothing(previous_indices)
                    previous_indices = Tuple{Int, Int}[]
                end
                push!(previous_indices, (i, mode.index))
                mode.index = index
            end
        end
        record_dense_sample!(recorded, rhs, state, t, record_index, boundary)
    finally
        if !isnothing(previous_indices)
            for (i, index) in previous_indices
                rhs.internal_states[i].index = index
            end
        end
    end
    return nothing
end

function interpolate_record_state!(state, integrator, t, rhs)
    if !NuriODE.record_slopes_pending(integrator)
        return NuriODE.record_state!(state, integrator, t)
    end
    # 추가 우변 평가 전후로 회로망 Newton의 시작값 등 블록 내부 상태를 보존한다.
    for internal_state in rhs.internal_states
        save_recording_state!(internal_state)
    end
    try
        return NuriODE.record_state!(state, integrator, t)
    finally
        for internal_state in rhs.internal_states
            restore_recording_state!(internal_state)
        end
    end
end

# 정확히 같은 시각이 서로 다르게 반올림된 경우에만 현재 블록의 사건 뒤 값을 기록할 수 있다.
record_rounded_event(block, mode, x, u, t, gap_s, index) = false

# 시간 적분기는 교차한 쪽을 택하므로, 정확한 표본 시각보다 몇 ulp 뒤에 사건을 돌려줄 수 있다.
# 상태가 있고 D = 0인 이산 블록의 새 출력 C x[k]는 직전 표본으로 이미 정해져 있다.
# 그 밖에는 오른쪽 값을 써야 하는 블록이 이번 사건을 직접 소유할 때만 기다린다.
function pending_sample_tick(rhs, integrator, t, right_s)
    if !isa(integrator, NuriODE.EventIntegrator) || !NuriODE.event_pending(integrator)
        return false
    end
    if t == right_s
        return true
    end
    gap_s = right_s - t
    if gap_s > 8 * eps(right_s)
        return false
    end
    guard = 0
    for i in eachindex(rhs.internal_states)
        mode = rhs.internal_states[i]
        block = rhs.system.blocks[i]
        if mode isa DiscreteStateSpaceMode && !isempty(mode.state)
            tick_s = (mode.sample + 1) * block.sample_time_s
            if abs(t - tick_s) <= eps(tick_s) && all(iszero, block.D)
                return true
            end
        end
        for index in 1:n_events(block)
            guard += 1
            if NuriODE.event_pending(integrator, guard)
                x = view(integrator.state, rhs.ranges[i])
                if record_rounded_event(block, mode, x, rhs.u[i], t, gap_s, index)
                    return true
                end
            end
        end
    end
    return false
end

function record_dense_outputs!(recorded, rhs, integrator, initial_state, times, indexed_sources=())
    record_dense_sample!(recorded, rhs, initial_state, first(times), 1)
    if any(records_history, rhs.system.blocks)
        return record_dense_history!(recorded, rhs, integrator, initial_state, times, indexed_sources)
    end
    state = similar(initial_state)
    record_index = 2
    deferred = false
    # 기록 시각마다 걸음을 자르면 기록 수가 늘수록 적분 걸음도 늘어난다 (문제 기록 1.22).
    # 풀이기의 간격을 유지하고 받아들인 걸음에 들어 있는 기록 시각을 모두 보간한다.
    while record_index <= length(times)
        NuriODE.advance_step!(integrator)
        right_s = NuriODE.integrator_time(integrator)
        while record_index <= length(times) && times[record_index] <= right_s
            recording_time_s = times[record_index]
            if pending_sample_tick(rhs, integrator, recording_time_s, right_s)
                deferred = true
                break
            end
            # 사건을 적용한 호출은 같은 시각에 머문다. 사건 전의 상태로 다시 보간하지 않는다.
            boundary = integrator isa NuriODE.EventIntegrator && !deferred && right_s - recording_time_s <= 2 * eps(right_s)
            state_time_s = deferred ? right_s : recording_time_s
            deferred = false
            interpolate_record_state!(state, integrator, state_time_s, rhs)
            if isempty(indexed_sources)
                record_dense_sample!(recorded, rhs, state, recording_time_s, record_index, boundary)
            else
                record_indexed_sample!(recorded, rhs, state, recording_time_s, record_index, indexed_sources, boundary)
            end
            record_index += 1
        end
    end
    return nothing
end

function record_history_sample!(rhs, indices, state, t, new_segment)
    evaluate_all_outputs!(rhs, state, t)
    for i in indices
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        record_history!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]),
            rhs.u[i], t, new_segment)
    end
    return nothing
end

function record_dense_history!(recorded, rhs, integrator, initial_state, times, indexed_sources=())
    indices = findall(records_history, rhs.system.blocks)
    left_s = first(times)
    record_history_sample!(rhs, indices, initial_state, left_s, true)
    state = similar(initial_state)
    record_index = 2
    deferred = false
    while record_index <= length(times)
        NuriODE.advance_step!(integrator)
        right_s = NuriODE.integrator_time(integrator)
        new_segment = right_s == left_s
        if !new_segment
            # 사건으로 끝난 걸음도 사건 전 상태로 마지막 마디를 기록한다.
            for fraction in (0.25, 0.5, 0.75)
                interior_s = left_s + fraction * (right_s - left_s)
                interpolate_record_state!(state, integrator, interior_s, rhs)
                record_history_sample!(rhs, indices, state, interior_s, false)
            end
        end
        interpolate_record_state!(state, integrator, right_s, rhs)
        record_history_sample!(rhs, indices, state, right_s, new_segment)
        left_s = right_s

        # 방금 채운 과거 값까지 이용하여 출력 시각의 지연과 이동 적분을 구한다.
        while record_index <= length(times) && times[record_index] <= right_s
            recording_time_s = times[record_index]
            if pending_sample_tick(rhs, integrator, recording_time_s, right_s)
                deferred = true
                break
            end
            # 사건을 적용한 호출은 같은 시각에 머문다. 사건 전의 상태로 다시 보간하지 않는다.
            boundary = integrator isa NuriODE.EventIntegrator && !deferred && right_s - recording_time_s <= 2 * eps(right_s)
            state_time_s = deferred ? right_s : recording_time_s
            deferred = false
            interpolate_record_state!(state, integrator, state_time_s, rhs)
            if isempty(indexed_sources)
                record_dense_sample!(recorded, rhs, state, recording_time_s, record_index, boundary)
            else
                record_indexed_sample!(recorded, rhs, state, recording_time_s, record_index, indexed_sources, boundary)
            end
            record_index += 1
        end
    end
    return nothing
end

function history_simulation_method(system, method)
    if any(records_history, system.blocks)
        if !isa(method, Union{DormandPrince, BDF, NDF}) ||
                any(block -> block isa CoSimulationBlock, system.blocks)
            throw(ArgumentError("delay and periodic estimator blocks need DormandPrince, BDF or NDF without co-simulation"))
        end
    end
    maximum_step_s = minimum(block_maximum_step_s, system.blocks; init=Inf)
    if isfinite(maximum_step_s) && method isa Union{DormandPrince, BDF, NDF}
        return NuriODE.with_maximum_step(method, maximum_step_s)
    end
    return method
end

"""
    simulate(system::BlockSystem, method::ODEMethod; t_end, n_steps, steady_start=false)

블록 시스템을 0초부터 종료 시각까지 적분한다.

    dX/dt = F(X,t)
    dt = t_end/n_steps

# 인자
- `system`: 연결된 블록 시스템. 상태와 신호는 블록별 SI 단위를 쓴다.
- `method`: 고정 단계 적분법 또는 가변 간격 적분법 BDF, NDF, DormandPrince.
- `t_end`: 유한한 양수 종료 시각 [s].
- `n_steps`: 양의 정수 단계 수 [무차원].
- `steady_start`: 참이면 블록의 초기 상태 대신, 시작 입력에서 dX/dt = 0인 상태에서 시작한다 (`find_steady_start!`).

초기 시각을 포함한 n_steps+1개 시점의 `SimulationResult`를 반환한다.
BDF와 NDF는 블록 연결에서 ∂F/∂X의 희소 구조를 구한다.
우변과 출력 기록은 시뮬레이션마다 준비한 타입별 커널 묶음과 블록별 작업 공간을 재사용한다.
가변 간격 방법은 기록 시각에서 걸음을 자르지 않고 걸음 안의 상태를 보간해 기록한다.
이벤트 블록이 있으면 가변 간격 풀이기로 gᵢ(x,u,t) = 0을 찾고 재설정 뒤 적분을 이어 간다.
이때 사용자가 최대 걸음 hₘₐₓ를 주지 않은 DormandPrince, BDF, NDF는 hₘₐₓ = min(블록 상한, t_end/50)을 쓴다
(Simulink 기본 최대 걸음. 큰 걸음이 입력에만 기대는 감시 함수의 교차를 건너뛰는 결함을 막는다).
사용자가 hₘₐₓ를 주면 min(사용자 값, 블록 상한)을 쓴다. 사건이 없는 시스템과 고정 간격 풀이기는 바꾸지 않는다.
고정 간격 풀이기는 사건을 지난 걸음을 되돌리고 사건 시각까지 짧은 걸음을 걸은 뒤 격자로 복귀한다.
연동 해석은 기록 시각인 매크로 구간 경계에서 걸음을 자른다. 매크로 간격 H = dt마다
출력을 기록하고 입력을 복사한 뒤, 연동 출력을 고정하여 중앙 상태를 전진시키고
복사한 입력으로 내부 상태를 전진시킨다.
잘못된 시간, 단계 수, 초기 상태 크기 또는 미연결 입력에는 `ArgumentError`를 던진다.
대수 루프를 풀다가 생긴 `ArgumentError`(예: 특이 야코비안)와 `ConvergenceError`는
메시지 앞에 "algebraic loop 루프 블록 이름:"을 붙여 다시 던진다.
"""
function simulate(system::BlockSystem, method::ODEMethod; t_end, n_steps, steady_start=false)
    if !isfinite(t_end) || t_end <= 0
        throw(ArgumentError("t_end must be positive and finite"))
    end
    if !isa(n_steps, Integer) || n_steps < 1
        throw(ArgumentError("n_steps must be a positive integer"))
    end
    if any(block -> n_events(block) > 0, system.blocks)
        result, _ = simulate_events(system, method; t_end, n_steps, steady_start)
        return result
    end
    method = history_simulation_method(system, method)
    rhs, x = prepare_simulation(system)
    initialize_from_inputs!(rhs, x, 0.0)
    if steady_start
        find_steady_start!(rhs, x, t_end)
    end
    times = collect(range(0., Float64(t_end), length=n_steps+1))
    integrator = simulation_integrator(method, rhs, x, times)
    recorded = Dict(name => zeros(n_outputs(block), n_steps+1) for (name, block) in zip(system.names, system.blocks))
    if method isa Union{DormandPrince, BDF, NDF} && !any(block -> block isa CoSimulationBlock, system.blocks)
        record_dense_outputs!(recorded, rhs, integrator, x, times)
        return SimulationResult(times, recorded, copy(system.names))
    end
    dt = Float64(t_end)/n_steps
    # 매 시각의 y = g(X,u,t)를 먼저 기록한 후 다음 상태를 적분한다.
    for n in eachindex(times)
        evaluate_all_outputs!(rhs, x, times[n])
        for i in eachindex(system.blocks)
            recorded[system.names[i]][:, n] = rhs.y[i]
        end
        # 종료 시각은 기록만 하고 추가 시간 단계는 진행하지 않는다.
        if n <= n_steps
            # Jacobi 연동: 모든 연동 입력을 현재 시각의 출력에서 복사한 뒤에만 전진한다.
            # 중앙 적분 중에는 내부 상태를 바꾸지 않아 연동 출력이 고정된다.
            held_inputs = Any[]
            for i in eachindex(system.blocks)
                push!(held_inputs, held_cosimulation_input(system.blocks[i], rhs, i))
            end
            x = advance_simulation!(integrator, rhs, x, times[n], dt, times[n + 1])
            for i in eachindex(system.blocks)
                advance_internal_state!(rhs.internal_states[i], system.blocks[i], held_inputs[i], times[n], dt)
            end
        end
    end
    return SimulationResult(times, recorded, copy(system.names))
end

simulation_integrator(method::ODEMethod, rhs, x, times) = method

function advance_simulation!(method::ODEMethod, rhs, x, t, dt, stop_s)
    return advance(method, rhs, x, t, dt)
end
