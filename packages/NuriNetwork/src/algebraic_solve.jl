# 대수 방정식 F(z;x,u,t) = 0을 위한 작업 공간과 Newton 풀이를 정의한다.

import NuriCore

mutable struct NetworkWorkspace
    modes::Vector{Int}
    z::Vector{Float64}
    residual::Vector{Float64}
    jacobian::Matrix{Float64}
    factorization::NuriCore.LUFactorization
    step::Vector{Float64}
    frozen::BitVector
    guard_values::Vector{Float64}
    cached::Bool
    cache_time_s::Float64
    cache_x::Vector{Float64}
    cache_u::Vector{Float64}
    cache_modes::Vector{Int}
    saved_z::Vector{Float64}
    saved_cached::Bool
    saved_cache_time_s::Float64
    saved_cache_x::Vector{Float64}
    saved_cache_u::Vector{Float64}
    saved_cache_modes::Vector{Int}
    factorized::Bool
    factorized_modes::Vector{Int}
    factorization_count::Int
    reduction::Union{Nothing, DependentStateReduction, VaryingConstraintReduction}
    reduction_x::Vector{Float64}
    # Newton 시작값의 사본. 수렴하지 못하면 z를 이 값으로 되돌린다.
    z_start::Vector{Float64}
    # 앞 Newton 반복의 보정량 (`cycle_step_scale!`).
    previous_step::Vector{Float64}
    # 모드를 마지막으로 정리한 시각 [s]. 그때의 감시 함수 값은 guard_values에 남아 있다.
    settled_time_s::Float64
    linearization::NetworkLinearization
end

function NetworkWorkspace(initial_algebraic::Vector{Float64}, initial_modes, state_count, input_count, guard_count)
    unknowns = length(initial_algebraic)
    factorization = NuriCore.LUFactorization(zeros(unknowns, unknowns), zeros(Int, unknowns))
    return NetworkWorkspace(copy(initial_modes), initial_algebraic, zeros(unknowns),
        zeros(unknowns, unknowns), factorization, zeros(unknowns), falses(length(initial_modes)),
        zeros(guard_count), false, NaN, zeros(state_count), zeros(input_count), copy(initial_modes),
        zeros(unknowns), false, NaN, zeros(state_count), zeros(input_count), copy(initial_modes),
        false, copy(initial_modes), 0, nothing, Float64[], zeros(unknowns), zeros(unknowns), NaN,
        NetworkLinearization(unknowns, state_count, input_count))
end

@inline function assemble_network!(residual, jacobian, block, point, modes)
    fill!(residual, 0.0)
    fill!(jacobian, 0.0)
    visit_groups!(evaluate!, (residual, jacobian), block.groups, point, modes)
    return nothing
end

# 각 벡터의 원소 타입을 알고 순회하며, 원래 부품 번호로 모드를 찾는다.
visit_groups!(callback, leading::Tuple, ::Tuple{}, p, modes) = nothing

@inline function visit_groups!(callback::F, leading::Tuple, groups::Tuple, p, modes) where {F}
    for entry in first(groups)
        callback(leading..., entry.component, entry.view, p, modes[entry.index])
    end
    return visit_groups!(callback, leading, Base.tail(groups), p, modes)
end

group_step_scale(::Tuple{}, p, step) = 1.0

@inline function group_step_scale(groups::Tuple, p, step)
    scale = 1.0
    for entry in first(groups)
        scale = min(scale, newton_step_scale(entry.component, entry.view, p, step))
    end
    return min(scale, group_step_scale(Base.tail(groups), p, step))
end

group_limit_step!(::Tuple{}, p, step) = nothing

@inline function group_limit_step!(groups::Tuple, p, step)
    for entry in first(groups)
        limit_newton_step!(entry.component, entry.view, p, step)
    end
    return group_limit_step!(Base.tail(groups), p, step)
end

function network_mode_labels(block, modes)
    labels = String[]
    for i in eachindex(block.views)
        if !isempty(block.views[i].guards)
            push!(labels, "$(block.names[i])=$(modes[i])")
        end
    end
    return "Modes: [$(join(labels, ", "))]"
end

@noinline function singular_network(block, modes, t)
    throw(ArgumentError("singular network equations at t = $t. Likely dependent states " *
        "(loop of capacitors/voltage sources/ideal diodes that are on, or a node joined only by inductors/current sources). " *
        network_mode_labels(block, modes)))
end

function factorize_network_coefficients!(work, block, t)
    try
        NuriCore.factorize_lu!(work.factorization)
    catch error
        if error isa ArgumentError
            singular_network(block, work.modes, t)
        end
        rethrow()
    end
    return nothing
end

function factorize_network!(work, block, point)
    work.factorized = false
    if !all(isfinite, work.jacobian)
        singular_network(block, work.modes, point.t)
    end
    # 선형 모드 준비가 실패하면 이전 LU도 덮어썼을 수 있으므로 다시 준비한다.
    prepare_mode = block.linear || work.factorization_count == 0 || work.modes != work.factorized_modes
    if prepare_mode
        left_null = left_null_space(work.jacobian)
        work.reduction = nothing
        if size(left_null, 2) > 0
            # 숨은 제약이 있는 회로망만 이 함수를 쓴다. `invokelatest`로 불러 처음 쓸 때만 번역한다.
            work.reduction = Base.invokelatest(prepare_dependent_states, work, block, point, left_null)
        end
    end
    if work.reduction === nothing
        copyto!(work.factorization.coefficients, work.jacobian)
        factorize_network_coefficients!(work, block, point.t)
    end
    if prepare_mode
        copyto!(work.factorized_modes, work.modes)
    end
    work.factorization_count += 1
    work.factorized = block.linear
    return nothing
end

# 1e-12는 식을 푸는 반올림 오차보다 작을 수 있다. 보정량이 더 줄지 않고 이미 1e-10 안이면 그 자리가 답이다.
function is_newton_finished(z, step, scale, last_step)
    size = maximum(abs, step; init=0.0)
    limit = max(1.0, maximum(abs, z; init=0.0))
    # 줄이기 전의 보정량이 이만큼 작으면 걸음 비율 (작은 유량의 한도)이 1보다 작아도 답이다.
    return size <= 1e-12 * limit || (scale == 1.0 && size >= last_step && size <= 1e-10 * limit)
end

# 이 반복 뒤에는 보정량이 배정도의 절반 자릿수까지 작아졌으면 끝낸다.
const NEWTON_STALL_ITERATION = 20
const NEWTON_STALL_MINIMUM_SIZE = 1e-3

"""
    is_newton_stalled(z, step, iteration)

막힘 유동으로 넘어가는 점처럼 식의 기울기가 0인 곳에서는 F의 반올림 ε이 해에 √ε만큼 나타난다. 그러면 보정량이 더 줄지
않고 해 근처를 맴돈다. 20번 넘게 반복했고 모든 미지수의 보정량이 그 미지수 크기의 √ε배 안이면 답으로 본다.
"""
function is_newton_stalled(z, step, iteration)
    if iteration < NEWTON_STALL_ITERATION
        return false
    end
    limit = sqrt(eps(Float64))
    return all(i -> abs(step[i]) <= limit * max(abs(z[i]), NEWTON_STALL_MINIMUM_SIZE), eachindex(z, step))
end

# 이 반복부터 보정량을 앞 반복과 견준다.
const NEWTON_CYCLE_ITERATION = 10

"""
    cycle_step_scale!(previous_step, step, iteration)

두 점을 오가는 Newton 반복에서 걸음을 절반으로 줄이는 비율이다. 유량이 √Δp에 비례하는 식은 유량이 0에 가까우면
보정량의 부호만 바뀌며 끝없이 되풀이된다. 보정량이 앞 반복과 크기가 같고 방향이 반대이면 0.5를 반환한다.
두 점의 가운데가 답에 가깝다. 다른 때는 1이고 해는 바뀌지 않는다.
"""
function cycle_step_scale!(previous_step, step, iteration)
    if iteration < NEWTON_CYCLE_ITERATION
        return 1.0
    end
    difference = 0.0
    size = 0.0
    for k in eachindex(step)
        difference += (step[k] + previous_step[k])^2
        size += step[k]^2
    end
    copyto!(previous_step, step)
    return iteration > NEWTON_CYCLE_ITERATION && difference < 0.01 * size ? 0.5 : 1.0
end

function solve_network_once!(work::NetworkWorkspace, block, x, u, t)
    if work.cached && t == work.cache_time_s && x == work.cache_x && u == work.cache_u && work.modes == work.cache_modes
        return nothing
    end
    if work.linearization.active && solve_linearized_network!(work, block, x, u, t)
        return nothing
    end
    work.cached = false
    # 실패하면 다음 시도가 발산한 값에서 시작하지 않도록 시작값을 되돌린다.
    copyto!(work.z_start, work.z)
    p = NetworkPoint(work.z, x, u, t)
    last_step = Inf
    for iteration in 1:200
        # 선형 회로망의 J는 모드가 바뀔 때 준비한다. 줄인 행렬은 상태에 따라 갱신할 수 있다.
        needs_factorization = !work.factorized || work.modes != work.factorized_modes
        reduction = work.reduction
        if needs_factorization || reduction === nothing
            assemble_network!(work.residual, work.jacobian, block, p, work.modes)
        end
        if needs_factorization
            factorize_network!(work, block, p)
            reduction = work.reduction
        end
        if reduction !== nothing
            # 줄인 식은 선형 회로망이면 한 번에, 비선형 회로망이면 Newton 반복으로 푼다.
            if block.linear
                solve_dependent_states!(work, block, p, reduction)
            elseif reduction isa VaryingConstraintReduction
                Base.invokelatest(solve_varying_constraints!, work, block, p, reduction)
            else
                solve_nonlinear_dependent_states!(work, block, p, reduction)
            end
            break
        end
        # J Δz = F를 풀어 현재 대수 해에서 보정량을 뺀다.
        NuriCore.lu_solve!(work.step, work.factorization, work.residual)
        if block.linear
            work.z .-= work.step
            break
        end
        # 부품이 정한 한도로 보정량 항목을 줄인 다음 걸음 비율을 정한다.
        group_limit_step!(block.groups, p, work.step)
        scale = group_step_scale(block.groups, p, work.step) *
            cycle_step_scale!(work.previous_step, work.step, iteration)
        work.z .-= scale .* work.step
        if is_newton_finished(work.z, work.step, scale, last_step) || is_newton_stalled(work.z, work.step, iteration)
            break
        end
        last_step = scale == 1.0 ? maximum(abs, work.step; init=0.0) : Inf
        if iteration == 200
            copyto!(work.z, work.z_start)
            throw(NuriCore.ConvergenceError("network Newton iteration did not converge at t = $t"))
        end
    end
    work.cache_time_s = t
    copyto!(work.cache_x, x)
    copyto!(work.cache_u, u)
    copyto!(work.cache_modes, work.modes)
    work.cached = true
    return nothing
end
