# 블록 출력을 계산하고 상태를 적분하여 궤적을 기록한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

"""
    SimulationResult(t, outputs, names)

시각별 모든 블록의 출력 궤적을 보관한다.

    outputs[name][:,n] = y_name(t[n])

# 인자
- `t`: 시각 벡터 [s].
- `outputs`: 블록별 SI 단위의 출력 행렬을 담은 사전.
- `names`: 블록 이름의 등록 순서.
"""
struct SimulationResult
    t::Vector{Float64}
    outputs::Dict{String, Matrix{Float64}}
    names::Vector{String}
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

function inputs!(system, y, u, i)
    for port in eachindex(u[i])
        source_index, source_port = system.connections[(i, port)]
        u[i][port] = y[source_index][source_port]
    end
end

function evaluate_outputs!(system, order, ranges, y, u, state, t)
    for i in order
        # 상태만으로 정해지는 출력은 입력을 읽지 않는다.
        if has_direct_feedthrough(system.blocks[i])
            inputs!(system, y, u, i)
        end
        outputs!(y[i], system.blocks[i], view(state, ranges[i]), u[i], t)
    end
end

struct SystemRHS
    system::BlockSystem
    order::Vector{Int}
    ranges::Vector{UnitRange{Int}}
    y::Vector{Vector{Float64}}
    u::Vector{Vector{Float64}}
end

function (context::SystemRHS)(state, t)
    system = context.system
    ranges = context.ranges
    y = context.y
    u = context.u
    # 미분식이 읽는 입력은 연결된 블록의 현재 출력이므로 출력을 먼저 구한다.
    # RK의 각 단계는 서로 다른 상태·시각을 쓰므로 단계마다 출력을 다시 평가한다.
    evaluate_outputs!(system, context.order, ranges, y, u, state, t)
    dx = zeros(length(state))
    for i in eachindex(system.blocks)
        inputs!(system, y, u, i)
        derivatives!(view(dx, ranges[i]), system.blocks[i], view(state, ranges[i]), u[i], t)
    end
    return dx
end

"""
    simulate(system::BlockSystem, method::ODEMethod; t_end, n_steps)

블록 시스템을 0초부터 종료 시각까지 적분한다.

    dX/dt = F(X,t)
    dt = t_end/n_steps

# 인자
- `system`: 연결된 블록 시스템. 상태와 신호는 블록별 SI 단위를 쓴다.
- `method`: 고정 간격 시간 적분법.
- `t_end`: 유한한 양수 종료 시각 [s].
- `n_steps`: 양의 정수 단계 수 [무차원].

초기 시각을 포함한 n_steps+1개 시점의 `SimulationResult`를 반환한다.
잘못된 시간, 단계 수, 초기 상태 크기, 미연결 입력 또는 대수 루프에는
`ArgumentError`를 던진다.
"""
function simulate(system::BlockSystem, method::ODEMethod; t_end, n_steps)
    if !isfinite(t_end) || t_end <= 0
        throw(ArgumentError("t_end must be positive and finite"))
    end
    if !isa(n_steps, Integer) || n_steps < 1
        throw(ArgumentError("n_steps must be a positive integer"))
    end
    order = execution_order(system)
    # 모든 블록의 상태를 하나로 이으면 중앙 적분기 하나가 전체 상태를 적분한다.
    # 각 블록은 미분식만 제공하는 모델 교환 방식이며, 구간으로 자기 상태를 찾는다.
    ranges = UnitRange{Int}[]
    x = Float64[]
    for block in system.blocks
        start = length(x)+1
        state = initial_state(block)
        if length(state) != n_states(block)
            throw(ArgumentError("initial_state length must equal n_states"))
        end
        append!(x, state)
        push!(ranges, start:length(x))
    end
    # 포트별 출력과 입력 저장소는 이 시뮬레이션에서만 공유한다.
    y = [zeros(n_outputs(block)) for block in system.blocks]
    u = [zeros(n_inputs(block)) for block in system.blocks]
    rhs = SystemRHS(system, order, ranges, y, u)
    times = collect(range(0., Float64(t_end), length=n_steps+1))
    recorded = Dict(name => zeros(n_outputs(block), n_steps+1) for (name, block) in zip(system.names, system.blocks))
    dt = Float64(t_end)/n_steps
    # 매 시각의 y = g(X,u,t)를 먼저 기록한 후 다음 상태를 적분한다.
    for n in eachindex(times)
        evaluate_outputs!(system, order, ranges, y, u, x, times[n])
        for i in eachindex(system.blocks)
            recorded[system.names[i]][:, n] = y[i]
        end
        # 종료 시각은 기록만 하고 추가 시간 단계는 진행하지 않는다.
        if n <= n_steps
            x = advance(method, rhs, x, times[n], dt)
        end
    end
    return SimulationResult(times, recorded, copy(system.names))
end
