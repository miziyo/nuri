# 052 시제품: BDF·NDF의 차분 Jacobian을 상태 제약 방향으로 투영하고 전체 벤치마크를 돌린다.
# J ← J − Cᵀ (C Cᵀ)⁻¹ C J. C는 현재 회로망 모드의 W_sᵀ ∂r/∂x (reduction.constraint_states)다.
# 사용: julia --project=. exp052_bench.jl  (저장소 루트에서)
using LinearAlgebra, SparseArrays, Printf
using NuriCore, NuriODE, NuriNetwork, NuriSystem

const ACTIVE = Ref(false)
const LOST = Ref(0.0)
const PROJECTIONS = Ref(0)

# 현재 회로망 작업 공간의 reduction에서 전체 상태의 C를 만든다.
# 종속 상태가 없는 모드에서는 reduction이 nothing이므로 투영하지 않는다.
function projection_matrix(problem, n)
    if !ACTIVE[]
        return nothing
    end
    rhs = problem.rhs!
    if !hasproperty(rhs, :internal_states)
        return nothing
    end
    rows = Matrix{Float64}[]
    columns = UnitRange{Int}[]
    for i in eachindex(rhs.internal_states)
        state = rhs.internal_states[i]
        if state isa NuriNetwork.NetworkWorkspace && state.reduction !== nothing
            push!(rows, state.reduction.constraint_states)
            push!(columns, rhs.ranges[i])
        end
    end
    if isempty(rows)
        return nothing
    end
    C = zeros(sum(size(r, 1) for r in rows), n)
    first_row = 0
    for (r, cols) in zip(rows, columns)
        C[first_row+1:first_row+size(r, 1), cols] .= r
        first_row += size(r, 1)
    end
    return C
end

function project_dense!(J, C)
    product = C * J
    J .-= C' * ((C * C') \ product)
    PROJECTIONS[] += 1
end

@eval NuriODE function evaluate_jacobian!(jacobian::Matrix, work, problem, x, t, floor)
    if isnothing(problem.jacobian!)
        evaluate_rhs!(work.base_rhs, work, problem, x, t)
        evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
        NuriCore.finite_difference_jacobian(evaluate, jacobian, work.trial, x, work.base_rhs; floor)
    else
        evaluate_callback!(problem.jacobian!, jacobian, x, t, "jacobian!")
    end
    C = Main.projection_matrix(problem, length(x))
    if !isnothing(C)
        Main.project_dense!(jacobian, C)
    end
    return nothing
end

@eval NuriODE function evaluate_jacobian!(jacobian::ColoredJacobian, work, problem, x, t, floor)
    matrix = jacobian.matrix
    if isnothing(problem.jacobian!)
        evaluate_rhs!(work.base_rhs, work, problem, x, t)
        evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
        NuriCore.colored_difference!(matrix, evaluate, x, work.base_rhs, jacobian.differences; floor)
    else
        fill!(nonzeros(matrix), 0.0)
        evaluate_callback!(problem.jacobian!, matrix, x, t, "jacobian!")
        if matrix.colptr != jacobian.column_pointers || rowvals(matrix) != jacobian.rows
            throw(ArgumentError("jacobian! must keep the jacobian_pattern structure"))
        end
    end
    C = Main.projection_matrix(problem, length(x))
    if !isnothing(C)
        dense = Matrix(matrix)
        Main.project_dense!(dense, C)
        rows = rowvals(matrix)
        values = nonzeros(matrix)
        for column in axes(matrix, 2), k in nzrange(matrix, column)
            values[k] = dense[rows[k], column]
            dense[rows[k], column] = 0.0
        end
        # 희소 구조 밖으로 나간 값의 크기 (구조가 투영을 담는지 본다).
        Main.LOST[] = max(Main.LOST[], maximum(abs, dense; init=0.0))
    end
    return nothing
end

function NuriSystem.simulate(system::NuriSystem.BlockSystem, method::Union{NuriODE.BDF, NuriODE.NDF}; t_end, n_steps)
    ACTIVE[] = true
    try
        return invoke(NuriSystem.simulate, Tuple{NuriSystem.BlockSystem, NuriODE.ODEMethod}, system, method;
            t_end, n_steps)
    finally
        ACTIVE[] = false
        end
end

include(joinpath(pwd(), "benchmarks", "run.jl"))
@printf("PROTO052 projections=%d max_lost=%.3e\n", PROJECTIONS[], LOST[])
