# 적분 문제, 방법 설정, 결과의 공개 타입을 정의한다.

"""
    ODEMethod

상미분방정식 dx/dt = f(x,t)를 적분하는 방법의 추상 타입이다.
시간 t는 [s], 상태 x는 각 성분의 SI 단위를 사용한다.
"""
abstract type ODEMethod end

"""
    ODEProblem(rhs!, x0, t_span; jacobian! = nothing)

초기값 문제 dx/dt = f(x,t), x(t₀) = x0을 정의한다.
`rhs!(dx, x, t)`는 f를 쓰고, 선택적인 `jacobian!(J, x, t)`는 ∂f/∂x를 쓴다.
출력 배열의 크기는 상태 성분 수로 정하며 콜백은 입력 상태를 보존해야 한다.
시간 구간 `(t₀, t_end)` [s]의 두 끝은 유한하고 t₀ < t_end여야 한다.
상태의 각 성분은 해당 물리량의 SI 단위를 사용한다.
"""
struct ODEProblem{RHS, Jacobian}
    rhs!::RHS
    x0::Vector{Float64}
    t_span::Tuple{Float64, Float64}
    jacobian!::Jacobian

    function ODEProblem(rhs!, x0, t_span; jacobian! = nothing)
        if length(t_span) != 2
            throw(ArgumentError("t_span must contain two times"))
        end
        t_start_s, t_end_s = Float64.(t_span)
        if !isfinite(t_start_s) || !isfinite(t_end_s) || t_end_s <= t_start_s
            throw(ArgumentError("t_span must contain finite times with t_end > t0"))
        end
        return new{typeof(rhs!), typeof(jacobian!)}(rhs!, Vector{Float64}(x0),
            (t_start_s, t_end_s), jacobian!)
    end
end

"""
    BDF(; order=5, relative_tolerance=1e-6, absolute_tolerance=1e-9)

가변 간격으로 a₀ x_next + Σ aⱼ x_history[j] = h f(x_next,t+h)를 푼다.
`order`는 최고 차수이며 1~5의 정수다. 허용 오차는 유한한 양수 스칼라다.
상대 허용 오차는 무차원이고 절대 허용 오차는 상태의 SI 단위를 따른다.
"""
struct BDF <: ODEMethod
    order::Int
    relative_tolerance::Float64
    absolute_tolerance::Float64

    function BDF(; order=5, relative_tolerance=1e-6, absolute_tolerance=1e-9)
        if !isa(order, Integer) || order < 1 || order > 5
            throw(ArgumentError("order must be an integer from 1 to 5"))
        end
        rtol = bdf_tolerance(relative_tolerance, "relative_tolerance")
        atol = bdf_tolerance(absolute_tolerance, "absolute_tolerance")
        return new(Int(order), rtol, atol)
    end
end

function bdf_tolerance(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a positive finite scalar"))
    end
    tolerance = Float64(value)
    if !isfinite(tolerance) || tolerance <= 0
        throw(ArgumentError("$name must be a positive finite scalar"))
    end
    return tolerance
end

"""
    ODEStatistics(steps, failed_steps, rhs_evaluations, jacobian_evaluations, lu_factorizations, linear_solves)

받아들인 단계, 간격을 줄여 다시 시도한 단계, f 평가, ∂f/∂x 평가,
Newton 행렬 M = a₀ I − h J의 분해와 선형 풀이 횟수를 기록한다.
전진 차분에 사용한 f 평가도 센다.
"""
struct ODEStatistics
    steps::Int
    failed_steps::Int
    rhs_evaluations::Int
    jacobian_evaluations::Int
    lu_factorizations::Int
    linear_solves::Int
end

"""
    ODESolution(t, x, statistics)

초기값과 받아들인 모든 단계의 상태 x[:, n] ≈ x(t[n])을 저장한다.
`t`의 단위는 [s], `x`는 성분별 SI 단위를 사용한다.
"""
struct ODESolution
    t::Vector{Float64}
    x::Matrix{Float64}
    statistics::ODEStatistics
end

function Base.:(==)(left::ODESolution, right::ODESolution)
    return left.t == right.t && left.x == right.x && left.statistics == right.statistics
end

function Base.hash(solution::ODESolution, seed::UInt)
    # 배열의 기본 해시는 부호 있는 0을 구분하지만 상태 비교의 ==는 구분하지 않는다.
    seed = hash(solution.statistics, seed)
    seed = hash(length(solution.t), seed)
    seed = hash(size(solution.x), seed)
    for time_s in solution.t
        seed = hash(time_s + 0.0, seed)
    end
    for value in solution.x
        seed = hash(value + 0.0, seed)
    end
    return seed
end
