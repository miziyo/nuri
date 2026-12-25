# 고정 모드에서 희소 대수식 F(z;x,u,t) = 0을 풀고 종속 상태는 조밀 경로에 맡긴다.

"""
    NetworkLinearSolver

대수 보정식 J Δz = F의 분해와 풀이 경로를 지정한다.
"""
abstract type NetworkLinearSolver end

"""
    DenseNetworkSolver

J Δz = F를 조밀 LU로 풀고, 종속 상태는 미분한 제약으로 처리한다.
"""
struct DenseNetworkSolver <: NetworkLinearSolver end

"""
    SparseNetworkSolver

J Δz = F를 블록 하삼각 순서로 풀고, 특이하면 조밀 경로를 사용한다.
"""
struct SparseNetworkSolver <: NetworkLinearSolver end

const SPARSE_NETWORK_MINIMUM_UNKNOWNS = 100
const DENSE_FALLBACK_MAXIMUM_UNKNOWNS = 2000

function network_linear_solver(requested, unknowns)
    if requested === :auto
        return unknowns < SPARSE_NETWORK_MINIMUM_UNKNOWNS ? DenseNetworkSolver() : SparseNetworkSolver()
    elseif requested === :dense
        return DenseNetworkSolver()
    elseif requested === :sparse
        return SparseNetworkSolver()
    end
    throw(ArgumentError("unknown linear_solver $requested; expected auto, dense, or sparse"))
end

mutable struct SparseNetworkWorkspace
    modes::Vector{Int}
    z::Vector{Float64}
    residual::Vector{Float64}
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
    prepared_modes::Vector{Int}
    writer::Union{Nothing, SparseJacobianWriter}
    factorization::Union{Nothing, NuriCore.BlockTriangularLU}
    factorized::Bool
    dense::Union{Nothing, NetworkWorkspace}
    using_dense::Bool
    dense_entries::Int
    dense_exits::Int
    pattern_rebuilds::Int
    # Newton 시작값의 사본. 수렴하지 못하면 z를 이 값으로 되돌린다.
    z_start::Vector{Float64}
    # 앞 Newton 반복의 보정량 (`cycle_step_scale!`).
    previous_step::Vector{Float64}
    # 모드를 마지막으로 정리한 시각 [s]. 그때의 감시 함수 값은 guard_values에 남아 있다.
    settled_time_s::Float64
    # 희소 LU의 피벗이 열의 최댓값의 이 비율 이하이면 특이하다고 본다.
    pivot_tolerance::Float64
    linearization::NetworkLinearization
end

# 처음에는 종속 상태를 찾을 만큼 크게 둔다. 조밀 경로가 종속 상태가 없다고 확인하면 0으로 바꾼다.
const SPARSE_PIVOT_TOLERANCE = 1e-12

function SparseNetworkWorkspace(block)
    N = block.unknowns
    modes = block.initial_modes
    return SparseNetworkWorkspace(copy(modes), copy(block.initial_algebraic), zeros(N), zeros(N),
        falses(length(modes)), zeros(length(block.directions)),
        false, NaN, zeros(length(block.initial)), zeros(block.input_count), copy(modes),
        zeros(N), false, NaN, zeros(length(block.initial)), zeros(block.input_count), copy(modes),
        copy(modes), nothing, nothing, false, nothing, false, 0, 0, 0, zeros(N), zeros(N), NaN, SPARSE_PIVOT_TOLERANCE,
        NetworkLinearization(N, length(block.initial), block.input_count))
end

function symbolic_network_factorization(pattern)
    try
        return NuriCore.BlockTriangularLU(pattern)
    catch error
        if error isa ArgumentError && startswith(error.msg, "structurally singular matrix")
            return nothing
        end
        rethrow()
    end
end

function rebuild_sparse_network!(work, block, point)
    previous = work.writer
    matrix = record_network_pattern(block, work.modes, work.residual, previous.matrix, point)
    writer = SparseJacobianWriter(matrix, false)
    work.writer = writer
    work.factorization = symbolic_network_factorization(matrix)
    work.pattern_rebuilds += 1
    assemble_network!(work.residual, writer, block, point, work.modes)
    return writer
end

function prepare_sparse_mode!(work, block)
    matrix = record_network_pattern(block, work.modes, work.residual)
    work.writer = SparseJacobianWriter(matrix, false)
    work.factorization = symbolic_network_factorization(matrix)
    work.factorized = false
    work.pivot_tolerance = SPARSE_PIVOT_TOLERANCE
    copyto!(work.prepared_modes, work.modes)
    return nothing
end

@noinline function prepare_dense_fallback!(work, block, point, matrix)
    N = block.unknowns
    if N > DENSE_FALLBACK_MAXIMUM_UNKNOWNS
        throw(ArgumentError("dependent states in large sparse networks are not supported " *
            "($N unknowns > $DENSE_FALLBACK_MAXIMUM_UNKNOWNS): " * network_mode_labels(block, work.modes)))
    end
    dense = work.dense
    if dense === nothing
        dense = NetworkWorkspace(work.z, block.initial_modes, length(block.initial),
            block.input_count, length(block.directions))
        dense.modes = work.modes
        work.dense = dense
    end

    # 희소 경로가 조립한 같은 점의 J로 기존 종속 상태 처리를 시작한다.
    dense.cached = false
    dense.factorized = false
    dense.factorization_count = 0
    copyto!(dense.jacobian, matrix)
    try
        factorize_network!(dense, block, point)
    catch
        # 이전 모드의 조밀 풀이를 다음 요청에서 재사용하지 않는다.
        work.writer = nothing
        rethrow()
    end
    if !work.using_dense
        work.dense_entries += 1
        work.using_dense = true
    end
    return dense
end

# 종속 상태가 없으면 작은 피벗은 유량이 0에 가까운 부품의 크기 차이 때문이다. 다음부터 희소 LU를 그대로 쓴다.
function leave_dense_path!(work, block)
    if !block.linear && work.dense.reduction === nothing && work.factorization !== nothing
        work.pivot_tolerance = 0.0
        work.using_dense = false
    end
    return nothing
end

function solve_sparse_step!(work, block, point)
    writer = work.writer
    assemble_network!(work.residual, writer, block, point, work.modes)
    if writer.outside
        writer = rebuild_sparse_network!(work, block, point)
    end
    factorization = work.factorization
    if factorization === nothing ||
            !NuriCore.factorize_block_triangular!(factorization, writer.matrix; pivot_tolerance=work.pivot_tolerance)
        dense = prepare_dense_fallback!(work, block, point, writer.matrix)
        solve_network!(dense, block, point.x, point.u, point.t)
        leave_dense_path!(work, block)
        return false
    end
    if work.using_dense
        work.dense_exits += 1
        work.using_dense = false
    end
    work.factorized = block.linear
    NuriCore.block_triangular_solve!(work.step, factorization, work.residual)
    return true
end

function solve_network_once!(work::SparseNetworkWorkspace, block, x, u, t)
    if work.cached && t == work.cache_time_s && x == work.cache_x && u == work.cache_u && work.modes == work.cache_modes
        return nothing
    end
    if work.linearization.active && solve_linearized_network!(work, block, x, u, t)
        return nothing
    end
    work.cached = false
    # 실패하면 다음 시도가 발산한 값에서 시작하지 않도록 시작값을 되돌린다.
    copyto!(work.z_start, work.z)
    point = NetworkPoint(work.z, x, u, t)
    if work.writer === nothing || work.modes != work.prepared_modes
        prepare_sparse_mode!(work, block)
    elseif work.using_dense
        solve_network!(work.dense, block, x, u, t)
        leave_dense_path!(work, block)
        cache_sparse_solution!(work, point)
        return nothing
    end
    last_step = Inf
    for iteration in 1:200
        if work.factorized
            assemble_network!(work.residual, NoJacobian(), block, point, work.modes)
            NuriCore.block_triangular_solve!(work.step, work.factorization, work.residual)
        elseif !solve_sparse_step!(work, block, point)
            break
        end
        if block.linear
            work.z .-= work.step
            break
        end
        # 부품이 정한 한도로 보정량 항목을 줄인 다음 걸음 비율을 정한다 (조밀 경로와 같다).
        group_limit_step!(block.groups, point, work.step)
        scale = group_step_scale(block.groups, point, work.step) *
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
    cache_sparse_solution!(work, point)
    return nothing
end

function cache_sparse_solution!(work, point)
    work.cache_time_s = point.t
    copyto!(work.cache_x, point.x)
    copyto!(work.cache_u, point.u)
    copyto!(work.cache_modes, work.modes)
    work.cached = true
    return nothing
end

"""
    solve_network!(work, block, x, u, t)

F(z;x,u,t) = 0을 Newton으로 푼다. 앞에서 푼 해에서 시작한다.
상태가 없거나 처음 상태일 때 그 시작값에서 수렴하지 못하면 회로망의 처음 시작값 (`block.initial_algebraic`)에서 한 번 더 푼다.
입력이 한순간에 크게 바뀌어 (밸브가 닫힘) 수렴하지 못하면 `follow_inputs!`로 앞 입력에서 새 입력까지 나누어 푼다.
밸브 회로 (작업 175)는 앞 해에서 시작해야 수렴하고, 표 펌프 회로 (작업 503)는 처음 시작값에서 수렴한다.
"""
function solve_network!(work::Union{NetworkWorkspace, SparseNetworkWorkspace}, block, x, u, t)
    try
        return solve_network_once!(work, block, x, u, t)
    catch failure
        if !isa(failure, Union{NuriCore.ConvergenceError, ArgumentError})
            rethrow()
        end
        # 특이 행렬로 멈추면 z에 발산한 값이 남는다. 다음 풀이가 거기서 시작하지 않게 한다.
        copyto!(work.z, all(isfinite, work.z_start) ? work.z_start : block.initial_algebraic)
        if !block.linear && follow_inputs!(work, block, x, u, t)
            return nothing
        end
        retry = failure isa NuriCore.ConvergenceError && x == block.initial && work.z != block.initial_algebraic
        if !retry && is_singular_failure(failure) && !block.linear && work.modes == work.cache_modes
            # 같은 모드에서 풀린 적이 있는 회로망이면 식의 구조가 아니라 시험 상태가 문제다. 적분기가 걸음을 줄이게 한다.
            throw(NuriCore.ConvergenceError(failure.msg))
        end
        retry || rethrow()
        copyto!(work.z, block.initial_algebraic)
        return solve_network_once!(work, block, x, u, t)
    end
end

# 행렬이 특이해서 실패했는가. 지원하지 않는 종속 상태의 오류는 걸음을 줄여도 풀리지 않으므로 그대로 알린다.
is_singular_failure(failure) =
    failure isa ArgumentError && startswith(failure.msg, "singular network equations")

const INPUT_FOLLOWING_SOLVES = 60

"""
    follow_inputs!(work, block, x, u, t) -> Bool

마지막으로 푼 입력 u₀와 상태 x₀에서 새 값까지 u₀ + λ (u − u₀), x₀ + λ (x − x₀)로 λ를 0에서 1로 올리며 푼다.
앞 λ의 해가 다음 풀이의 시작값이다. 실패하면 λ의 간격을 1/4로, 성공하면 두 배로 바꾼다.
입력이 그대로이거나 λ = 1에 닿지 못하면 시작값을 되돌리고 `false`를 준다.
"""
function follow_inputs!(work, block, x, u, t)
    if !isfinite(work.cache_time_s) || u == work.cache_u || !all(isfinite, work.z_start)
        return false
    end
    first_u, first_x, first_z = copy(work.cache_u), copy(work.cache_x), copy(work.z_start)
    copyto!(work.z, first_z)
    fraction, increment = 0.0, 0.25
    for _ in 1:INPUT_FOLLOWING_SOLVES
        target = min(1.0, fraction + increment)
        trial_u = target == 1 ? u : first_u .+ target .* (u .- first_u)
        trial_x = target == 1 ? x : first_x .+ target .* (x .- first_x)
        try
            solve_network_once!(work, block, trial_x, trial_u, t)
        catch failure
            if !isa(failure, Union{NuriCore.ConvergenceError, ArgumentError})
                rethrow()
            end
            copyto!(work.z, work.z_start)
            increment /= 4
            continue
        end
        if target == 1
            return true
        end
        fraction = target
        increment *= 2
    end
    copyto!(work.z, first_z)
    copyto!(work.cache_u, first_u)
    copyto!(work.cache_x, first_x)
    work.cached = false
    return false
end
