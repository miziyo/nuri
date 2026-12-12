# 052 시제품: BDF·NDF의 차분 Jacobian을 상태 제약 방향으로 투영하고 전체 벤치마크를 돌린다.
# J ← J − Cᵀ (C Cᵀ)⁻¹ C J. C는 현재 회로망 모드의 W_sᵀ ∂r/∂x (reduction.constraint_states)다.
# 사용: julia --project=. prototypes/052-dependent-drift/check_points.jl  (저장소 루트에서)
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


# 051a 실패 5점, CD1 출력 어긋남, 047 회귀 시험 (DS2, SY2 rtol 1e-12)을 투영 전후로 잰다.
include(joinpath(pwd(), "benchmarks", "gear_load_fixtures.jl"))
include(joinpath(pwd(), "benchmarks", "gear_fixtures.jl"))
include(joinpath(pwd(), "benchmarks", "synchronizer_fixtures.jl"))
using .GearLoadFixtures, .GearFixtures, .SynchronizerFixtures
using NuriODE: BDF, NDF

function run_system(system, method, project; t_end, n_steps)
    if project
        return simulate(system, method; t_end, n_steps)
    end
    return invoke(NuriSystem.simulate, Tuple{NuriSystem.BlockSystem, NuriODE.ODEMethod}, system, method; t_end, n_steps)
end

const R45 = 3.1622776601683795e-5
for project in (false, true)
    println("==== projection = ", project)
    for (name, M, rtol) in (("SL1", BDF, R45), ("SL1", NDF, 1e-4), ("SL1", NDF, R45), ("ST1", BDF, 1e-5), ("VE2", NDF, 1e-4),
            ("SL1", BDF, 1e-6), ("SL1", BDF, 1e-8), ("VE1", BDF, 1e-4))
        method = M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        try
            result = run_system(GearLoadFixtures.build_gear_load_system(name), method, project;
                t_end=GEAR_LOAD_END_S, n_steps=GEAR_LOAD_STEPS)
            rows = name in ("ST1", "HT1", "VE2") ? [1, 3, 5] : [1, 3]
            records = hcat(result.t, permutedims(result.outputs["net"][rows, :]))
            err = GearLoadFixtures.gear_relative_error(gear_load_reference(name), records)
            @printf("%s %s rtol=%.6e reference=%.3e events=%d\n", name, M, rtol, err, length(result.events))
        catch e
            @printf("%s %s rtol=%.6e FAILED %s\n", name, M, rtol, first(sprint(showerror, e), 60))
        end
    end
    for (M, rtol) in ((BDF, 1e-4), (NDF, 1e-4), (BDF, 1e-6))
        method = M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        result = run_system(GearFixtures.build_gear_system("CD1"), method, project; t_end=GEAR_END_S, n_steps=GEAR_STEPS)
        y = result.outputs["net"]
        violation = maximum(abs.(0.2 .* y[1, :] .+ y[3, :])) / maximum(abs, y[1, :])
        @printf("CD1 %s rtol=%.0e violation=%.3e\n", M, rtol, violation)
    end
    for (name, M) in (("DS2", BDF), ("DS2", NDF), ("SY2", BDF), ("SY2", NDF))
        method = M(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
        result = run_system(build_synchronizer_system(name), method, project;
            t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
        err = synchronizer_relative_error(synchronizer_outputs(result, name), synchronizer_reference(name))
        @printf("%s %s rtol=1e-12 reference=%.3e events=%d\n", name, M, err, length(result.events))
    end
end
@printf("PROTO052 projections=%d max_lost=%.3e\n", PROJECTIONS[], LOST[])
