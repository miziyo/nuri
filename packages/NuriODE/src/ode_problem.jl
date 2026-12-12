# 적분 문제, 방법 설정, 결과의 공개 타입을 정의한다.

using SparseArrays: SparseMatrixCSC

"""
    ODEMethod

상미분방정식 dx/dt = f(x,t)를 적분하는 방법의 추상 타입이다.
시간 t는 [s], 상태 x는 각 성분의 SI 단위를 사용한다.
"""
abstract type ODEMethod end

"""
    ODEProblem(rhs!, x0, t_span; jacobian! = nothing, jacobian_pattern = nothing,
        state_constraints = nothing)

초기값 문제 dx/dt = f(x,t), x(t₀) = x0을 정의한다.
`rhs!(dx, x, t)`는 f를 쓰고, 선택적인 `jacobian!(J, x, t)`는 ∂f/∂x를 쓴다.
출력 배열의 크기는 상태 성분 수로 정하며 콜백은 입력 상태를 보존해야 한다.
시간 구간 `(t₀, t_end)` [s]의 두 끝은 유한하고 t₀ < t_end여야 한다.
상태의 각 성분은 해당 물리량의 SI 단위를 사용한다.
`jacobian_pattern`은 ∂f/∂x의 N×N 희소 구조다. 저장된 0도 구조에 포함한다.
구조를 주면 적분기가 대각을 추가한 뒤, 같은 행을 공유하지 않는 열을 함께
차분한다. `jacobian!`을 함께 주면 콜백은 대각을 포함한 희소 구조를 보존한다.
`state_constraints`는 `nothing` 또는 인수 없는 콜백이다. 콜백은 현재 모드의
제약이 없으면 `nothing`, 있으면 C f(x,t) = 0을 만족하는 k×N `Matrix{Float64}`인 C를
반환한다. 행렬 객체가 같으면 제약 계수도 같아야 한다.
BDF·NDF는 Newton 행렬의 Jacobian을 J ← J − Cᵀ (C Cᵀ)⁻¹ C J로 투영한다.
DOPRI5는 이 값을 쓰지 않는다.
"""
struct ODEProblem{RHS, Jacobian, Pattern, Constraints}
    rhs!::RHS
    x0::Vector{Float64}
    t_span::Tuple{Float64, Float64}
    jacobian!::Jacobian
    jacobian_pattern::Pattern
    state_constraints::Constraints

    function ODEProblem(rhs!, x0, t_span; jacobian! = nothing, jacobian_pattern = nothing,
            state_constraints = nothing)
        if length(t_span) != 2
            throw(ArgumentError("t_span must contain two times"))
        end
        t_start_s, t_end_s = Float64.(t_span)
        if !isfinite(t_start_s) || !isfinite(t_end_s) || t_end_s <= t_start_s
            throw(ArgumentError("t_span must contain finite times with t_end > t0"))
        end
        if !isnothing(jacobian_pattern)
            N = length(x0)
            if !isa(jacobian_pattern, SparseMatrixCSC) || size(jacobian_pattern) != (N, N)
                throw(ArgumentError("jacobian_pattern must be an N×N sparse matrix"))
            end
        end
        return new{typeof(rhs!), typeof(jacobian!), typeof(jacobian_pattern), typeof(state_constraints)}(
            rhs!, Vector{Float64}(x0), (t_start_s, t_end_s), jacobian!, jacobian_pattern, state_constraints)
    end
end

"""
    BDF(; order=5, variable_order=true, relative_tolerance=1e-6, absolute_tolerance=1e-9,
        maximum_step_s=Inf, auto_scale_absolute_tolerance=false)

가변 간격으로 a₀ x_next + Σ aⱼ x_history[j] = h f(x_next,t+h)를 푼다.
`order`는 최고 차수이며 1~5의 정수다. 허용 오차는 유한한 양수 스칼라다.
상대 허용 오차는 무차원이고 절대 허용 오차는 상태의 SI 단위를 따른다.
`variable_order`가 참이면 q−1, q, q+1의 후진 차분 오차 추정으로 차수를 고른다.
거짓이면 시작 이력이 충분해지는 대로 `order`까지 올라가 그 차수를 유지한다.
`maximum_step_s`는 걸음 간격 h의 상한 [s]이며 양수 또는 Inf다.
`auto_scale_absolute_tolerance`가 참이면 성분 i의 절대 허용치를 걸음마다
atolᵢ = max(atol, rtol pᵢ)로 바꾼다. pᵢ = max(|x₀ᵢ|, 지금까지 받아들인 걸음 끝의 |xᵢ|)이며
Simulink의 AutoScaleAbsTol과 같은 뜻이다. 오차 가중치는 wᵢ = max(atolᵢ, rtol max(|x_histᵢ|, |estimateᵢ|))다.
거짓(기본값)이면 atolᵢ = atol이다.
"""
struct BDF <: ODEMethod
    order::Int
    variable_order::Bool
    relative_tolerance::Float64
    absolute_tolerance::Float64
    maximum_step_s::Float64
    auto_scale_absolute_tolerance::Bool

    function BDF(; order=5, variable_order=true, relative_tolerance=1e-6,
            absolute_tolerance=1e-9, maximum_step_s=Inf, auto_scale_absolute_tolerance=false)
        settings = bdf_settings(order, variable_order, relative_tolerance, absolute_tolerance)
        return new(settings..., checked_maximum_step(maximum_step_s), auto_scale_absolute_tolerance)
    end
end

"""
    NDF(; order=5, variable_order=true, relative_tolerance=1e-6, absolute_tolerance=1e-9,
        maximum_step_s=Inf, auto_scale_absolute_tolerance=false)

수치 미분 공식 Σₘ₌₁^q ∇ᵐ x_next/m − κ_q γ_q (x_next − x_pred) = h f(x_next,t+h)를 푼다.
γ_q = Σⱼ₌₁^q 1/j이며, 1~5차의 κ_q는 차례로 −0.1850, −1/9, −0.0823, −0.0415, 0이다.
국소 오차 추정에 C_q = κ_q γ_q + 1/(q+1)을 쓴다.
BDF보다 오차 상수가 작아지지만 3·4차의 안정 각도는 86°·73°에서 80°·66°로 줄어든다.
차수와 허용 오차의 설정은 BDF와 같다. 간격 h는 [s]다.
`maximum_step_s`는 걸음 간격 h의 상한 [s]이며 양수 또는 Inf다.
`auto_scale_absolute_tolerance`가 참이면 BDF와 같이 atolᵢ = max(atol, rtol pᵢ),
pᵢ = max(|x₀ᵢ|, 지금까지 받아들인 걸음 끝의 |xᵢ|)를 쓴다 (기본값 거짓이면 atolᵢ = atol).
"""
struct NDF <: ODEMethod
    order::Int
    variable_order::Bool
    relative_tolerance::Float64
    absolute_tolerance::Float64
    maximum_step_s::Float64
    auto_scale_absolute_tolerance::Bool

    function NDF(; order=5, variable_order=true, relative_tolerance=1e-6,
            absolute_tolerance=1e-9, maximum_step_s=Inf, auto_scale_absolute_tolerance=false)
        settings = bdf_settings(order, variable_order, relative_tolerance, absolute_tolerance)
        return new(settings..., checked_maximum_step(maximum_step_s), auto_scale_absolute_tolerance)
    end
end

function checked_maximum_step(value)
    if !isa(value, Real)
        throw(ArgumentError("maximum_step_s must be positive or Inf"))
    end
    step_s = Float64(value)
    if isnan(step_s) || step_s <= 0
        throw(ArgumentError("maximum_step_s must be positive or Inf"))
    end
    return step_s
end

"""
    component_absolute_tolerance(method, state_peak, i)

성분 i의 절대 허용치 atolᵢ를 반환한다. `method.auto_scale_absolute_tolerance`가 참이면

    atolᵢ = max(atol, rtol pᵢ)

이고 pᵢ = `state_peak[i]`는 지금까지 본 |xᵢ|의 최댓값이다 (단위는 상태 xᵢ와 같다).
거짓이면 `state_peak`를 읽지 않고 atolᵢ = atol이다.
"""
@inline function component_absolute_tolerance(method, state_peak, i)
    atol = method.absolute_tolerance
    if method.auto_scale_absolute_tolerance
        return max(atol, method.relative_tolerance * state_peak[i])
    end
    return atol
end

"""
    update_state_peak!(state_peak, state)

받아들인 걸음 끝의 상태 x로 pᵢ ← max(pᵢ, |xᵢ|)를 갱신한다.
"""
function update_state_peak!(state_peak, state)
    for i in eachindex(state_peak)
        state_peak[i] = max(state_peak[i], abs(state[i]))
    end
    return nothing
end

"""
    with_maximum_step(method, maximum_step_s)

DormandPrince, BDF, NDF의 다른 설정을 유지하고 걸음 상한 [s]을
hₘₐₓ = min(기존 상한, maximum_step_s)로 바꾼 방법을 반환한다.
"""
function with_maximum_step(method::Union{BDF, NDF}, maximum_step_s)
    limit_s = checked_maximum_step(maximum_step_s)
    return typeof(method)(; order=method.order, variable_order=method.variable_order,
        relative_tolerance=method.relative_tolerance, absolute_tolerance=method.absolute_tolerance,
        maximum_step_s=min(method.maximum_step_s, limit_s),
        auto_scale_absolute_tolerance=method.auto_scale_absolute_tolerance)
end

function bdf_settings(order, variable_order, relative_tolerance, absolute_tolerance)
    if !isa(order, Integer) || order < 1 || order > 5
        throw(ArgumentError("order must be an integer from 1 to 5"))
    end
    if !isa(variable_order, Bool)
        throw(ArgumentError("variable_order must be true or false"))
    end
    rtol = bdf_tolerance(relative_tolerance, "relative_tolerance")
    atol = bdf_tolerance(absolute_tolerance, "absolute_tolerance")
    return Int(order), variable_order, rtol, atol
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
