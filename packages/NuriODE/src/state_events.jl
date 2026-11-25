# 상태 이벤트의 감시 함수, 초기값 문제, 결과를 정의한다.

"""
    StateEvents(guards!, directions; terminal=fill(true, length(directions)),
                affect!=nothing, observe!=nothing, max_events=100_000)

`guards!(g, x, t)`가 상태 x와 시각 t [s]에서 감시 함수 gᵢ(x,t)를 쓴다.
`directions`는 gᵢ = 0의 하강(−1), 양쪽(0), 상승(+1) 교차를 고른다.
`affect!(x, t, indices)`는 함께 일어난 종료 사건의 번호를 오름차순으로
받아 상태를 x⁺ = R(x⁻,t)로 바꾼다. 적분기는 x⁺에서 다시 시작한다.
`observe!(x, t, index)`는 비종료 사건의 상태 복사본을 받는다.
`max_events`는 함께 일어난 종료 사건을 한 번으로 세는 재시작 상한이다.
"""
struct StateEvents{Guards, Affect, Observe}
    guards!::Guards
    directions::Vector{Int}
    terminal::Vector{Bool}
    affect!::Affect
    observe!::Observe
    max_events::Int

    function StateEvents(guards!, directions; terminal=fill(true, length(directions)),
            affect! = nothing, observe! = nothing, max_events=100_000)
        if isempty(directions)
            throw(ArgumentError("events need at least one guard"))
        end
        for direction in directions
            if !isa(direction, Integer) || direction < -1 || direction > 1
                throw(ArgumentError("event directions must be -1, 0 or 1"))
            end
        end
        if length(terminal) != length(directions)
            throw(ArgumentError("terminal must have one entry per guard"))
        end
        if any(terminal) && isnothing(affect!)
            throw(ArgumentError("terminal events need affect!"))
        end
        return new{typeof(guards!), typeof(affect!), typeof(observe!)}(
            guards!, Vector{Int}(directions), Vector{Bool}(terminal), affect!, observe!, max_events)
    end
end

"""
    EventProblem(problem::ODEProblem, events::StateEvents)

초기값 문제 dx/dt = f(x,t)에 감시 조건 gᵢ(x,t) = 0과 상태 재설정을 붙인다.
"""
struct EventProblem{Problem<:ODEProblem, Events<:StateEvents}
    problem::Problem
    events::Events
end

"""
    EventRecord(time_s, index, terminal, state)

gᵢ(x,t) = 0을 검출한 시각 [s], 감시 함수 번호, 종료 여부, 사건 전 상태 x⁻를 기록한다.
"""
struct EventRecord
    time_s::Float64
    index::Int
    terminal::Bool
    state::Vector{Float64}
end

"""
    EventSolution(t, x, events, statistics, restarts, guard_evaluations)

시각 t [s]마다 초기값과 받아들인 상태 x[:, n] ≈ x(t[n])를 보관한다.
종료 사건에서는 궤적에 x⁺, 사건 목록에 x⁻를 저장한다.
통계는 재시작 전후 모든 적분기의 합이며 감시 함수 호출은 별도로 센다.
"""
struct EventSolution
    t::Vector{Float64}
    x::Matrix{Float64}
    events::Vector{EventRecord}
    statistics::ODEStatistics
    restarts::Int
    guard_evaluations::Int
end
