# 시제품: NuriSystem 블록 층의 이벤트 처리 (C21 순간 충돌, 연속 접촉).
# 블록 모드는 시제품에서 블록 구조체의 가변 필드에 둔다 (명세에서는 블록별 내부 상태로 둔다).
# 사용: julia --project=. prototypes/015-state-events/blocks_proto.jl <output.csv>

include("events_core.jl")

using NuriSystem
const NS = NuriSystem

# ---------------------------------------------------------------- 시제품 블록과 이벤트 인터페이스

n_events(::NS.Block) = 0

"""Abs: y = |u|. 이벤트 없음 (Simulink Abs의 영점 교차는 쓰지 않는다)."""
struct AbsBlock <: NS.Block end
NS.n_inputs(::AbsBlock) = 1
NS.n_outputs(::AbsBlock) = 1
NS.has_direct_feedthrough(::AbsBlock) = true
NS.outputs!(y, ::AbsBlock, x, u, t) = (y[1] = abs(u[1]); nothing)

"""Switch: y = (모드 ? u₁ : u₃). 모드는 u₂ > threshold로 정하고, 걸음 안에서는 고정한다.
이벤트: g = u₂ − threshold, 양쪽 방향, 종료 (모드를 다시 정한다)."""
mutable struct SwitchBlock <: NS.Block
    threshold::Float64
    upper::Bool
end
SwitchBlock(threshold) = SwitchBlock(threshold, false)
NS.n_inputs(::SwitchBlock) = 3
NS.n_outputs(::SwitchBlock) = 1
NS.has_direct_feedthrough(::SwitchBlock) = true
NS.outputs!(y, b::SwitchBlock, x, u, t) = (y[1] = b.upper ? u[1] : u[3]; nothing)
n_events(::SwitchBlock) = 1
event_directions(::SwitchBlock) = [0]
event_terminal(::SwitchBlock) = [true]
event_values!(g, b::SwitchBlock, x, u, t) = (g[1] = u[2] - b.threshold; nothing)
apply_event!(x, b::SwitchBlock, u, t, index) = nothing
refresh_mode!(b::SwitchBlock, x, u, t) = (b.upper = u[2] > b.threshold; nothing)

"""Toggle: 입력이 지정 방향으로 0을 지나면 출력(0 또는 1)을 뒤집는다. 직접 전달 없음.
이벤트: g = u₁, 종료."""
mutable struct ToggleBlock <: NS.Block
    direction::Int
    initial::Float64
    value::Float64
end
ToggleBlock(direction, initial) = ToggleBlock(direction, initial, initial)
NS.n_inputs(::ToggleBlock) = 1
NS.n_outputs(::ToggleBlock) = 1
NS.has_direct_feedthrough(::ToggleBlock) = false
NS.outputs!(y, b::ToggleBlock, x, u, t) = (y[1] = b.value; nothing)
n_events(::ToggleBlock) = 1
event_directions(b::ToggleBlock) = [b.direction]
event_terminal(::ToggleBlock) = [true]
event_values!(g, b::ToggleBlock, x, u, t) = (g[1] = u[1]; nothing)
apply_event!(x, b::ToggleBlock, u, t, index) = (b.value = 1.0 - b.value; nothing)
refresh_mode!(b::ToggleBlock, x, u, t) = nothing

"""HitCrossing: 입력이 지정 방향으로 0을 지나면 그 시각과 모든 블록 출력을 기록한다. 비종료.
출력은 입력 그대로 (직접 전달)."""
struct HitCrossingBlock <: NS.Block
    direction::Int
end
NS.n_inputs(::HitCrossingBlock) = 1
NS.n_outputs(::HitCrossingBlock) = 1
NS.has_direct_feedthrough(::HitCrossingBlock) = true
NS.outputs!(y, b::HitCrossingBlock, x, u, t) = (y[1] = u[1]; nothing)
n_events(::HitCrossingBlock) = 1
event_directions(b::HitCrossingBlock) = [b.direction]
event_terminal(::HitCrossingBlock) = [false]
event_values!(g, b::HitCrossingBlock, x, u, t) = (g[1] = u[1]; nothing)
refresh_mode!(b::HitCrossingBlock, x, u, t) = nothing

"""제한 2차 적분기 (Simulink "Integrator, Second-Order Limited"의 하한과 재초기화).
상태 [x, v], 입력 u₁ = 가속도, u₂ = 하한에 닿을 때의 새 속도. 출력 [x, v].
이벤트 1: x − lower가 아래로 0을 지남 → x ← lower, v ← u₂. u₂ < rest_speed이면 정지 모드 (v = 0).
이벤트 2: 정지 모드에서 u₁이 위로 0을 지남 → 정지 모드를 끝낸다."""
mutable struct LimitedSecondOrderBlock <: NS.Block
    x0::Float64
    v0::Float64
    lower::Float64
    rest_speed::Float64
    resting::Bool
end
LimitedSecondOrderBlock(x0, v0, lower, rest_speed) = LimitedSecondOrderBlock(x0, v0, lower, rest_speed, false)
NS.n_inputs(::LimitedSecondOrderBlock) = 2
NS.n_outputs(::LimitedSecondOrderBlock) = 2
NS.n_states(::LimitedSecondOrderBlock) = 2
NS.initial_state(b::LimitedSecondOrderBlock) = [b.x0, b.v0]
NS.has_direct_feedthrough(::LimitedSecondOrderBlock) = false
NS.outputs!(y, b::LimitedSecondOrderBlock, x, u, t) = (y[1] = x[1]; y[2] = x[2]; nothing)
function NS.derivatives!(dx, b::LimitedSecondOrderBlock, x, u, t)
    if b.resting
        dx[1] = 0.0
        dx[2] = 0.0
    else
        dx[1] = x[2]
        dx[2] = u[1]
    end
    return nothing
end
n_events(::LimitedSecondOrderBlock) = 2
event_directions(::LimitedSecondOrderBlock) = [-1, 1]
event_terminal(::LimitedSecondOrderBlock) = [true, true]
function event_values!(g, b::LimitedSecondOrderBlock, x, u, t)
    if b.resting
        g[1] = 1.0
        g[2] = u[1]
    else
        g[1] = x[1] - b.lower
        g[2] = -1.0
    end
    return nothing
end
function apply_event!(x, b::LimitedSecondOrderBlock, u, t, index)
    if index == 1
        x[1] = b.lower
        x[2] = u[2]
        if u[2] < b.rest_speed
            x[2] = 0.0
            b.resting = true
        end
    else
        b.resting = false
    end
    return nothing
end
refresh_mode!(b::LimitedSecondOrderBlock, x, u, t) = nothing

# ---------------------------------------------------------------- 블록 층 이벤트 드라이버

function system_events(system)
    entries = Tuple{Int, Int}[]
    directions = Int[]
    terminal = Bool[]
    for (i, block) in enumerate(system.blocks)
        for k in 1:n_events(block)
            push!(entries, (i, k))
            push!(directions, event_directions(block)[k])
            push!(terminal, event_terminal(block)[k])
        end
    end
    return entries, directions, terminal
end

function refresh_all!(rhs, x, t)
    NS.evaluate_outputs!(rhs, rhs.groups, x, t)
    for (i, block) in enumerate(rhs.system.blocks)
        if n_events(block) > 0
            NS.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            refresh_mode!(block, view(x, rhs.ranges[i]), rhs.u[i], t)
        end
    end
    return nothing
end

# 블록 시스템을 이벤트와 함께 풀고 기록 격자의 출력, 종료 사건 목록, 비종료 사건 스냅숏을 돌려준다.
function simulate_events(system, method; t_end, n_steps)
    rhs, x = NS.prepare_simulation(system)
    entries, directions, terminal = system_events(system)
    times = collect(range(0.0, t_end; length=n_steps + 1))
    g_block = zeros(2)
    function guards!(g, state, t)
        NS.evaluate_outputs!(rhs, rhs.groups, state, t)
        for (j, (i, k)) in enumerate(entries)
            block = system.blocks[i]
            NS.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            event_values!(g_block, block, view(state, rhs.ranges[i]), rhs.u[i], t)
            g[j] = g_block[k]
        end
        return nothing
    end
    terminal_log = Tuple{Float64, String, Int}[]
    snapshots = Tuple{Float64, String, Int, Vector{Vector{Float64}}}[]
    function affect!(state, t, indices)
        # 모든 리셋은 사건 직전 값으로 읽는다: 먼저 입력을 모두 복사한다.
        NS.evaluate_outputs!(rhs, rhs.groups, state, t)
        held = Dict{Int, Vector{Float64}}()
        for j in indices
            i = entries[j][1]
            NS.inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            held[i] = copy(rhs.u[i])
        end
        for j in indices
            i, k = entries[j]
            push!(terminal_log, (t, system.names[i], k))
            apply_event!(view(state, rhs.ranges[i]), system.blocks[i], held[i], t, k)
        end
        refresh_all!(rhs, state, t)
        return nothing
    end
    function observe!(state, t, j)
        i, k = entries[j]
        NS.evaluate_outputs!(rhs, rhs.groups, state, t)
        push!(snapshots, (t, system.names[i], k, [copy(y) for y in rhs.y]))
        return nothing
    end
    recorded = Vector{Vector{Vector{Float64}}}()
    function record!(state, t)
        NS.evaluate_outputs!(rhs, rhs.groups, state, t)
        push!(recorded, [copy(y) for y in rhs.y])
        return nothing
    end
    refresh_all!(rhs, x, 0.0)
    stats = run_events((dx, state, t) -> rhs(dx, state, t), x, 0.0, times[2:end], method;
        guards!, directions, terminal, affect!, observe!, record!)
    return (; terminal_log, snapshots, recorded, stats, names=system.names)
end

# ---------------------------------------------------------------- C21 모델

function link!(system, from, to)
    source, source_port = split(from, ":")
    target, target_port = split(to, ":")
    return connect!(system, (String(source), parse(Int, source_port)), (String(target), parse(Int, target_port)))
end

function bounce_system(; drag=0.002, rest_speed=1e-10)
    system = BlockSystem()
    add_block!(system, "ball", LimitedSecondOrderBlock(10.0, 0.0, 0.0, rest_speed))
    add_block!(system, "speed", AbsBlock())
    add_block!(system, "v_speed", Product(2))
    add_block!(system, "drag", Gain(-drag))
    add_block!(system, "gravity", Constant(-9.81))
    add_block!(system, "acceleration", Sum([1, 1]))
    add_block!(system, "restitution", Gain(-0.9))
    link!(system, "ball:2", "speed:1")
    link!(system, "ball:2", "v_speed:1")
    link!(system, "speed:1", "v_speed:2")
    link!(system, "v_speed:1", "drag:1")
    link!(system, "drag:1", "acceleration:1")
    link!(system, "gravity:1", "acceleration:2")
    link!(system, "acceleration:1", "ball:1")
    link!(system, "ball:2", "restitution:1")
    link!(system, "restitution:1", "ball:2")
    return system
end

function contact_system()
    system = BlockSystem()
    add_block!(system, "v", Integrator(0.0))
    add_block!(system, "x", Integrator(10.0))
    add_block!(system, "w", Integrator(0.0))
    add_block!(system, "speed", AbsBlock())
    add_block!(system, "v_speed", Product(2))
    add_block!(system, "drag", Gain(-0.002))
    add_block!(system, "gravity", Constant(-9.81))
    add_block!(system, "flight_acceleration", Sum([1, 1]))
    add_block!(system, "spring", Gain(-1e6))
    add_block!(system, "damper", Gain(-500.0))
    add_block!(system, "force", Sum([1, 1]))
    add_block!(system, "contact_acceleration", Sum([1, 1]))
    add_block!(system, "acceleration", SwitchBlock(0.5))
    add_block!(system, "minus_v", Gain(-1.0))
    add_block!(system, "relax", Gain(-2000.0))
    add_block!(system, "w_rate", SwitchBlock(0.5))
    add_block!(system, "y", Sum([1, 1]))
    add_block!(system, "guard", SwitchBlock(0.5))
    add_block!(system, "mode", ToggleBlock(-1, 0.0))
    add_block!(system, "apex", HitCrossingBlock(0))
    link!(system, "acceleration:1", "v:1")
    link!(system, "v:1", "x:1")
    link!(system, "w_rate:1", "w:1")
    link!(system, "v:1", "speed:1")
    link!(system, "v:1", "v_speed:1")
    link!(system, "speed:1", "v_speed:2")
    link!(system, "v_speed:1", "drag:1")
    link!(system, "drag:1", "flight_acceleration:1")
    link!(system, "gravity:1", "flight_acceleration:2")
    link!(system, "x:1", "spring:1")
    link!(system, "v:1", "damper:1")
    link!(system, "spring:1", "force:1")
    link!(system, "damper:1", "force:2")
    link!(system, "force:1", "contact_acceleration:1")
    link!(system, "gravity:1", "contact_acceleration:2")
    link!(system, "contact_acceleration:1", "acceleration:1")
    link!(system, "mode:1", "acceleration:2")
    link!(system, "flight_acceleration:1", "acceleration:3")
    link!(system, "v:1", "minus_v:1")
    link!(system, "w:1", "relax:1")
    link!(system, "minus_v:1", "w_rate:1")
    link!(system, "mode:1", "w_rate:2")
    link!(system, "relax:1", "w_rate:3")
    link!(system, "x:1", "y:1")
    link!(system, "w:1", "y:2")
    link!(system, "force:1", "guard:1")
    link!(system, "mode:1", "guard:2")
    link!(system, "y:1", "guard:3")
    link!(system, "guard:1", "mode:1")
    link!(system, "v:1", "apex:1")
    return system
end

function contact_extrema(result)
    index(name) = findfirst(==(name), result.names)
    x_index = index("x")
    w_index = index("w")
    a_index = index("acceleration")
    m_index = index("mode")
    heights = [10.0]
    depressions = Float64[]
    for (t, name, k, outputs) in result.snapshots
        if outputs[a_index][1] < 0
            push!(heights, outputs[x_index][1])
        elseif outputs[m_index][1] > 0.5
            push!(depressions, outputs[w_index][1])
        end
    end
    return heights, depressions
end

function bounce_times(result)
    return [t for (t, name, k) in result.terminal_log if name == "ball" && k == 1]
end

if abspath(PROGRAM_FILE) == @__FILE__
    include(joinpath(@__DIR__, "ode_sweeps.jl"))
    proto = @__DIR__
    drag_reference = read_column(joinpath(proto, "bounces_drag.csv"))
    linear_reference = read_column(joinpath(proto, "bounces_linear.csv"))
    heights_ref, depressions_ref = read_continuous(joinpath(proto, "continuous_reference.csv"))
    open(ARGS[1], "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in ("dopri5", "bdf", "ndf")
            for m in 0:2:36
                tolerance = 10.0^(-(3 + m / 4))
                method = method_for(name, tolerance, 1.0)
                bounce_n_steps = 30
                result = simulate_events(bounce_system(), method; t_end=30.0, n_steps=bounce_n_steps)
                bounces = bounce_times(result)
                drag_scd = length(bounces) >= 30 ? -log10(maximum(abs.(bounces[1:30] .- drag_reference[1:30]))) : NaN
                elapsed = timed(() -> simulate_events(bounce_system(), method; t_end=30.0, n_steps=bounce_n_steps))
                linear = bounce_times(simulate_events(bounce_system(; drag=0.0), method; t_end=30.0, n_steps=bounce_n_steps))
                n = min(100, length(linear))
                linear_error = maximum(abs.(linear[1:n] .- linear_reference[1:n]))
                @printf("%-6s tol=%.2e bounce: count=%d scd30=%.2f limit=%.3e linear: count=%d max|dt|%d=%.3e limit=%.3e calls=%d time=%.3e\n",
                    name, tolerance, length(bounces), drag_scd, bounces[end] - 25.589457570117118,
                    length(linear), n, linear_error, linear[end] - 27.129019335614225, result.stats.calls, elapsed)
                println(io, "bounce_drag,", name, ",", tolerance, ",", tolerance, ",", drag_scd, ",",
                    result.stats.steps, ",", result.stats.failed, ",", result.stats.calls, ",", elapsed)
                contact_method = method_for(name, tolerance, 1e-3)
                contact = simulate_events(contact_system(), contact_method; t_end=4.5, n_steps=45)
                heights, depressions = contact_extrema(contact)
                contact_scd = NaN
                if length(heights) >= 10 && length(depressions) >= 10
                    h_error = maximum(abs.(heights[2:10] .- heights_ref[2:10]) ./ abs.(heights_ref[2:10]))
                    w_error = maximum(abs.(depressions[1:10] .- depressions_ref[1:10]) ./ abs.(depressions_ref[1:10]))
                    contact_scd = -log10(max(h_error, w_error))
                end
                contact_elapsed = timed(() -> simulate_events(contact_system(), contact_method; t_end=4.5, n_steps=45))
                @printf("%-6s tol=%.2e contact: scd=%.2f h=%d w=%d calls=%d time=%.3e\n", name, tolerance, contact_scd,
                    length(heights), length(depressions), contact.stats.calls, contact_elapsed)
                println(io, "contact,", name, ",", tolerance, ",", tolerance * 1e-3, ",", contact_scd, ",",
                    contact.stats.steps, ",", contact.stats.failed, ",", contact.stats.calls, ",", contact_elapsed)
            end
        end
    end
end
