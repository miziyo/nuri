# 시제품 017b: 회로망 핵심(network_core.jl)을 NuriSystem 블록으로 감싼다.
# 017a 뒤의 main에서 simulate(밀집 기록)로 푼다. 시제품의 NuriODE 층 결과와 다른 점:
#   - LU 분해: LAPACK lu 대신 NuriCore의 부분 피벗 LU (AGENTS.md: 순수 Julia)
#   - 모드와 Newton 시작값은 블록 내부 상태(simulation_internal_state)에 둔다
#   - 처음 모드 맞추기는 start_mode!에서 한다. 정확히 0인 감시 함수는 짧은 시간 δ 뒤의 상태·입력(시스템이 계산)으로 정한다
#   - 감시 함수 값이 정확히 0이면 지금 모드 쪽의 가장 작은 수(±floatmin)로 보고한다 (EXACT_ZERO_RULE)
#   - Newton 실패를 NaN으로 바꾸지 않는다 (오류)
# 사용: include 후 NetworkBlock(network)를 NuriSystem.add_block!로 더한다.

import NuriSystem
import NuriCore
include(joinpath(@__DIR__, "network_core.jl"))
include(joinpath(@__DIR__, "network_components.jl"))

const EXACT_ZERO_RULE = Ref(false)   # 시험용. 015의 재시작 탐침(t₀ + δ) 때문에 효과가 없어 끈다
const SOLVE_COUNT = Ref(0)

struct NetworkBlock <: NuriSystem.Block
    network::Network
    owner::Vector{Int}          # 감시 함수 번호 → 부품 번호
    directions::Vector{Int}
end

function NetworkBlock(network::Network)
    owner = zeros(Int, network.n_guards)
    for (index, view) in enumerate(network.views)
        owner[view.guards] .= index
    end
    directions = Int[]
    for c in network.components
        append!(directions, guard_directions(c))
    end
    return NetworkBlock(network, owner, directions)
end

mutable struct NetworkMode
    modes::Vector{Int}
    z::Vector{Float64}
    F::Vector{Float64}
    J::Matrix{Float64}
    factorization::NuriCore.LUFactorization
    step::Vector{Float64}
    frozen::Vector{Int}
    g::Vector{Float64}
    dx::Vector{Float64}
    # 같은 (t, x, u)의 풀이를 다시 하지 않도록 마지막 값을 보관한다.
    cached::Bool
    cache_t::Float64
    cache_x::Vector{Float64}
    cache_u::Vector{Float64}
    cache_modes::Vector{Int}
    factorized::Bool
    factorized_modes::Vector{Int}
end

function NetworkMode(network::Network)
    n = n_unknowns(network)
    modes = [initial_mode(c) for c in network.components]
    factorization = NuriCore.LUFactorization(zeros(n, n), zeros(Int, n))
    return NetworkMode(modes, zeros(n), zeros(n), zeros(n, n), factorization, zeros(n), Int[],
        zeros(network.n_guards), zeros(network.n_states), false, NaN,
        zeros(network.n_states), zeros(network.n_inputs), copy(modes), false, copy(modes))
end

NuriSystem.n_inputs(block::NetworkBlock) = block.network.n_inputs
NuriSystem.n_outputs(block::NetworkBlock) = block.network.n_outputs
NuriSystem.n_states(block::NetworkBlock) = block.network.n_states
NuriSystem.initial_state(block::NetworkBlock) = initial_state_vector(block.network)
NuriSystem.has_direct_feedthrough(block::NetworkBlock) = block.network.n_inputs > 0
NuriSystem.n_events(block::NetworkBlock) = block.network.n_guards
NuriSystem.event_directions(block::NetworkBlock) = copy(block.directions)
NuriSystem.event_terminal(block::NetworkBlock) = fill(true, block.network.n_guards)
NuriSystem.simulation_internal_state(block::NetworkBlock) = NetworkMode(block.network)

# ------------------------------------------------------------ 대수 풀이 (NuriCore LU)
function assemble_mode!(mode::NetworkMode, network::Network, p::NetworkPoint)
    fill!(mode.F, 0.0)
    fill!(mode.J, 0.0)
    for (index, c) in enumerate(network.components)
        evaluate!(mode.F, mode.J, c, network.views[index], p, mode.modes[index])
    end
    return nothing
end

function factorize_mode!(mode::NetworkMode, network::Network, t)
    if all(isfinite, mode.J)
        copyto!(mode.factorization.coefficients, mode.J)
        try
            NuriCore.factorize_lu!(mode.factorization)
            return nothing
        catch err
            if !(err isa ArgumentError)
                rethrow()
            end
        end
    end
    names = String[]
    for k in eachindex(mode.modes)
        if n_guards(network.components[k]) > 0
            push!(names, "$(network.component_names[k])=$(mode.modes[k])")
        end
    end
    throw(ErrorException("singular network equations at t = $t. Likely dependent states. Modes: [$(join(names, ", "))]"))
end

const REUSE_LINEAR_FACTORIZATION = Ref(true)

function solve_mode!(mode::NetworkMode, network::Network, x, u, t)
    if mode.cached && t == mode.cache_t && x == mode.cache_x && u == mode.cache_u && mode.modes == mode.cache_modes
        return mode.z
    end
    SOLVE_COUNT[] += 1
    p = NetworkPoint(mode.z, x, u, t)
    linear = all(is_linear, network.components)
    converged = false
    for iteration in 1:200
        assemble_mode!(mode, network, p)
        # 선형 회로망의 야코비안은 모드로만 정해진다. 모드가 같으면 앞의 분해를 다시 쓴다.
        if !(linear && REUSE_LINEAR_FACTORIZATION[] && mode.factorized && mode.modes == mode.factorized_modes)
            factorize_mode!(mode, network, t)
            mode.factorized = linear
            copyto!(mode.factorized_modes, mode.modes)
        end
        NuriCore.lu_solve!(mode.step, mode.factorization, mode.F)
        if linear
            mode.z .-= mode.step
            converged = true
            break
        end
        scale = 1.0
        for (index, c) in enumerate(network.components)
            scale = min(scale, newton_step_scale(c, network.views[index], p, mode.step))
        end
        mode.z .-= scale .* mode.step
        if scale == 1.0 && maximum(abs, mode.step; init=0.0) <= 1e-12 * max(1.0, maximum(abs, mode.z; init=0.0))
            converged = true
            break
        end
    end
    if !converged
        throw(ErrorException("network Newton iteration did not converge at t = $t"))
    end
    mode.cached = true
    mode.cache_t = t
    copyto!(mode.cache_x, x)
    copyto!(mode.cache_u, u)
    copyto!(mode.cache_modes, mode.modes)
    return mode.z
end

# ------------------------------------------------------------ 블록 함수
function NuriSystem.simulation_derivatives!(dx, block::NetworkBlock, x, u, t, mode::NetworkMode, workspace)
    network = block.network
    solve_mode!(mode, network, x, u, t)
    p = NetworkPoint(mode.z, x, u, t)
    for (index, c) in enumerate(network.components)
        state_derivatives!(dx, c, network.views[index], p, mode.modes[index])
    end
    return nothing
end

function NuriSystem.simulation_output!(y, block::NetworkBlock, x, u, t, mode::NetworkMode, workspace)
    network = block.network
    solve_mode!(mode, network, x, u, t)
    p = NetworkPoint(mode.z, x, u, t)
    for (index, c) in enumerate(network.components)
        outputs!(y, c, network.views[index], p, mode.modes[index])
    end
    return nothing
end

function NuriSystem.derivatives!(dx, block::NetworkBlock, x, u, t)
    mode = NetworkMode(block.network)
    NuriSystem.refresh_mode!(mode, block, x, u, t)
    return NuriSystem.simulation_derivatives!(dx, block, x, u, t, mode, nothing)
end

function NuriSystem.outputs!(y, block::NetworkBlock, x, u, t)
    mode = NetworkMode(block.network)
    NuriSystem.refresh_mode!(mode, block, x, u, t)
    return NuriSystem.simulation_output!(y, block, x, u, t, mode, nothing)
end

# 감시 함수의 부호가 그 부품의 모드와 맞는 쪽 (모드가 맞으면 g가 이 쪽에 있다).
#   방향 +1: g ≤ 0이 맞는 쪽 → 0을 −floatmin으로
#   방향  0: 부품의 모드가 정한다 (차단형 지수 다이오드: 모드 0은 v ≤ 0 쪽 −, 모드 1은 v > 0 쪽 +)
function zero_side(c::Component, mode_value, local_guard)
    return -1.0
end

function zero_side(c::ExponentialDiode, mode_value, local_guard)
    if mode_value == 1
        return 1.0
    end
    return -1.0
end

function NuriSystem.event_values!(g, block::NetworkBlock, x, u, t, mode::NetworkMode)
    network = block.network
    solve_mode!(mode, network, x, u, t)
    p = NetworkPoint(mode.z, x, u, t)
    for (index, c) in enumerate(network.components)
        guards!(g, c, network.views[index], p, mode.modes[index])
    end
    if EXACT_ZERO_RULE[]
        for guard in eachindex(g)
            if g[guard] == 0
                index = block.owner[guard]
                local_guard = guard - first(network.views[index].guards) + 1
                g[guard] = zero_side(network.components[index], mode.modes[index], local_guard) * floatmin(Float64)
            end
        end
    end
    return nothing
end

function NuriSystem.apply_event!(x, block::NetworkBlock, u, t, index, mode::NetworkMode)
    network = block.network
    component = block.owner[index]
    local_guard = index - first(network.views[component].guards) + 1
    mode.modes[component] = next_mode(network.components[component], mode.modes[component], local_guard)
    push!(mode.frozen, component)
    return nothing
end

# 지금 값과 맞지 않는 모드를 고친다 (network_core.jl의 settle_modes!와 같은 규칙, probe 없음).
function NuriSystem.refresh_mode!(mode::NetworkMode, block::NetworkBlock, x, u, t)
    network = block.network
    g = mode.g
    for round in 1:(2 * length(network.components) + 2)
        solve_mode!(mode, network, x, u, t)
        p = NetworkPoint(mode.z, x, u, t)
        for (index, c) in enumerate(network.components)
            guards!(g, c, network.views[index], p, mode.modes[index])
        end
        changed = false
        for (index, c) in enumerate(network.components)
            if index in mode.frozen || n_guards(c) == 0
                continue
            end
            view = network.views[index]
            directions = guard_directions(c)
            for (local_guard, guard) in enumerate(view.guards)
                if directions[local_guard] == 0
                    new_mode = settled_mode(c, view, p, mode.modes[index])
                    switch = new_mode != mode.modes[index]
                else
                    switch = g[guard] > 0
                end
                if switch
                    mode.modes[index] = next_mode(c, mode.modes[index], local_guard)
                    changed = true
                    break
                end
            end
        end
        if !changed
            empty!(mode.frozen)
            return nothing
        end
    end
    throw(ErrorException("network modes did not settle at t = $t"))
end

# 시작 모드 정리. refresh_mode!와 같되, 방향 +1 감시 함수가 정확히 0이면
# 짧은 시간 뒤의 점 (x_probe, u_probe, t_probe)에서 지금 모드로 다시 계산한 값의 부호로 정한다.
# x_probe = x + δ dx/dt, u_probe = 다른 블록의 출력을 (x_probe, t + δ)에서 계산한 입력 (시스템이 준다).
function start_mode!(mode::NetworkMode, block::NetworkBlock, x, u, t, x_probe, u_probe, t_probe)
    network = block.network
    g = mode.g
    g_probe = zeros(network.n_guards)
    z_probe = zeros(length(mode.z))
    for round in 1:(2 * length(network.components) + 2)
        solve_mode!(mode, network, x, u, t)
        p = NetworkPoint(mode.z, x, u, t)
        for (index, c) in enumerate(network.components)
            guards!(g, c, network.views[index], p, mode.modes[index])
        end
        probed = false
        changed = false
        for (index, c) in enumerate(network.components)
            if n_guards(c) == 0
                continue
            end
            view = network.views[index]
            directions = guard_directions(c)
            for (local_guard, guard) in enumerate(view.guards)
                if g[guard] == 0 && !probed
                    # 지금 모드 그대로 탐침 점에서 풀고 감시 함수와 z를 보관한다.
                    solve_mode!(mode, network, x_probe, u_probe, t_probe)
                    copyto!(z_probe, mode.z)
                    p_saved = NetworkPoint(z_probe, x_probe, u_probe, t_probe)
                    for (k, other) in enumerate(network.components)
                        guards!(g_probe, other, network.views[k], p_saved, mode.modes[k])
                    end
                    solve_mode!(mode, network, x, u, t)
                    probed = true
                end
                if directions[local_guard] == 0
                    # 양쪽 방향: 지금 값이 0이면 탐침 점의 값으로 모드를 정한다.
                    if g[guard] == 0
                        p_probe = NetworkPoint(z_probe, x_probe, u_probe, t_probe)
                        switch = settled_mode(c, view, p_probe, mode.modes[index]) != mode.modes[index]
                    else
                        switch = settled_mode(c, view, p, mode.modes[index]) != mode.modes[index]
                    end
                elseif g[guard] > 0
                    switch = true
                elseif g[guard] == 0
                    switch = g_probe[guard] > 0
                else
                    switch = false
                end
                if switch
                    mode.modes[index] = next_mode(c, mode.modes[index], local_guard)
                    changed = true
                    break
                end
            end
        end
        if !changed
            empty!(mode.frozen)
            return nothing
        end
    end
    throw(ErrorException("network modes did not settle at t = $t"))
end

# NuriSystem의 시작 모드 정리를 흉내 낸다 (017b에서 NuriSystem에 넣을 동작).
# 시작(처음 호출)에서만: dx = f(x, t), x_probe = x + δ dx, 모든 출력을 (x_probe, t + δ)에서 계산해 u_probe를 얻는다.
const START_PROBE_TIME_S = Ref(1e-9)
const STARTED = Ref(false)
const USE_START_PROBE = Ref(true)
const START_PROBE_STEPS = Ref(3)
# 기본 시작 모드 정리: 탐침 점을 쓰지 않는 블록은 refresh_mode!와 같다.
start_mode!(mode, block, x, u, t, x_probe, u_probe, t_probe) = NuriSystem.refresh_mode!(mode, block, x, u, t)

function standard_refresh!(rhs, ranges, state, t)
    NuriSystem.evaluate_all_outputs!(rhs, state, t)
    for (i, _) in ranges
        NuriSystem.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        NuriSystem.refresh_mode!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]), rhs.u[i], t)
    end
    return nothing
end

# 순서: (1) 지금과 같은 refresh, (2) 그 모드로 탐침 점, (3) 블록마다 start_mode!.
# (1)을 먼저 해야 위쪽 Switch 같은 블록의 처음 모드가 맞은 뒤 탐침 입력을 계산한다.
const SEEN_RHS = IdDict{Any, Bool}()
function NuriSystem.refresh_event_modes!(rhs, ranges, state, t)
    standard_refresh!(rhs, ranges, state, t)
    # 시작은 이 우변 객체를 처음 본 호출이다 (시뮬레이션마다 새 우변을 만든다).
    first_call = !haskey(SEEN_RHS, rhs)
    SEEN_RHS[rhs] = true
    if !first_call || !USE_START_PROBE[]
        return nothing
    end
    delta_s = START_PROBE_TIME_S[]
    dx = zeros(length(state))
    # 지금 모드 그대로 Euler 걸음을 START_PROBE_STEPS번 밟는다.
    # 한 번이면 1차 도함수가 0인 시작(예: 인덕터 뒤의 다이오드 전압 ∝ t²)을 0으로 본다.
    state_probe = copy(state)
    for j in 0:(START_PROBE_STEPS[] - 1)
        rhs(dx, state_probe, t + j * delta_s)
        state_probe .+= delta_s .* dx
    end
    t_probe = t + START_PROBE_STEPS[] * delta_s
    NuriSystem.evaluate_all_outputs!(rhs, state_probe, t_probe)
    u_probe = Vector{Vector{Float64}}()
    for i in eachindex(rhs.system.blocks)
        NuriSystem.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        push!(u_probe, copy(rhs.u[i]))
    end
    NuriSystem.evaluate_all_outputs!(rhs, state, t)
    for (i, _) in ranges
        NuriSystem.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        start_mode!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]), rhs.u[i], t,
            state_probe[rhs.ranges[i]], u_probe[i], t_probe)
    end
    return nothing
end

# 시뮬레이션 하나를 시작하기 전에 부른다. δ = 1e-9 (t_end − t₀) (시제품 network_core.jl과 같다).
const START_PROBE_TIME_S_DEFAULT = 1e-9
function prepare_start_probe!(t_end)
    START_PROBE_TIME_S[] = 1e-9 * t_end
    return nothing
end
