# 052 시제품: BDF·NDF의 차분 Jacobian을 상태 제약 방향으로 투영하고 전체 벤치마크를 돌린다.
# J ← J − Cᵀ (C Cᵀ)⁻¹ C J. C는 회로망 모드 준비 때의 W_sᵀ ∂r/∂x (상태 제약 계수)다.
# 사용: julia --project=. exp052_bench.jl  (저장소 루트에서)
using LinearAlgebra, SparseArrays, Printf
using NuriCore, NuriODE, NuriNetwork, NuriSystem

const CUR_C = Ref(zeros(0, 0))
const ACTIVE = Ref(false)
const LOST = Ref(0.0)
const PROJECTIONS = Ref(0)

@eval NuriNetwork function update_constraint_rows!(reduction)
    Main.CUR_C[] = copy(reduction.constraint_states)
    constraint_states = reduction.constraint_states
    derivative_matrix = reduction.derivative_matrix
    constraint_rows = reduction.constraint_rows
    for column in axes(constraint_rows, 2), constraint in axes(constraint_states, 1)
        value = 0.0
        for state_index in axes(derivative_matrix, 1)
            value += constraint_states[constraint, state_index] * derivative_matrix[state_index, column]
        end
        constraint_rows[constraint, column] = value
    end
    return nothing
end

function projection_matrix(n)
    C = CUR_C[]
    if !ACTIVE[] || isempty(C) || size(C, 2) != n
        return nothing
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
    C = Main.projection_matrix(length(x))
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
    end
    C = Main.projection_matrix(length(x))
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
    CUR_C[] = zeros(0, 0)
    ACTIVE[] = true
    try
        return invoke(NuriSystem.simulate, Tuple{NuriSystem.BlockSystem, NuriODE.ODEMethod}, system, method;
            t_end, n_steps)
    finally
        ACTIVE[] = false
        CUR_C[] = zeros(0, 0)
    end
end


include(joinpath(pwd(), "benchmarks", "gear_fixtures.jl"))
using .GearFixtures
using NuriODE: BDF, NDF
for project in (false, true)
    for (M, rtol) in ((BDF, 1e-4), (NDF, 1e-4), (BDF, 1e-6))
        if project
            records, result = gear_records("CD1", M(; relative_tolerance=rtol, absolute_tolerance=1e-3rtol))
            y = result.outputs["net"]
        else
            system = GearFixtures.build_gear_system("CD1")
            result = invoke(NuriSystem.simulate, Tuple{NuriSystem.BlockSystem, NuriODE.ODEMethod}, system,
                M(; relative_tolerance=rtol, absolute_tolerance=1e-3rtol); t_end=GEAR_END_S, n_steps=GEAR_STEPS)
            y = result.outputs["net"]
        end
        viol = maximum(abs.(0.2 .* y[1, :] .+ 1.0 .* y[3, :])) / maximum(abs, y[1, :])
        @printf("CD1 %s %.0e projection=%s relative output violation %.3e\n", M, rtol, project, viol)
    end
end
