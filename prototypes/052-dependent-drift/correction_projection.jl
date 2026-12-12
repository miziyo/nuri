# 052 실험: BDF/NDF 종속 상태 어긋남이 차분 Jacobian의 Cᵀ 방향 오차 때문인지 확인한다.
# 사용: julia --project=. exp052.jl  (저장소 루트에서)
using Printf, LinearAlgebra
using NuriODE, NuriNetwork, NuriSystem
using NuriODE: BDF, NDF
const ROOT = pwd()
include(joinpath(ROOT, "benchmarks", "gear_load_fixtures.jl"))
include(joinpath(ROOT, "benchmarks", "gear_fixtures.jl"))
using .GearLoadFixtures, .GearFixtures

const CUR_C = Ref(zeros(0, 0))
const PROJECT = Ref(false)
const CHECKS = Float64[]          # 모드 준비 때의 |Wᵀ r| / max(1, scale)
const DRIFT = Ref(0.0)            # 차분 Jacobian 계산 때 본 max |C x| / (|C| |x|) (c0 = 0 가정)
const CJ = Ref(0.0)               # 투영 전 max |C J| / (|C| |J|)
const JTYPE = Ref{Any}(nothing)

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

@eval NuriNetwork function check_state_constraints(left_null, offset_residual, t)
    for constraint in axes(left_null, 2)
        value = 0.0
        scale = 0.0
        for row in axes(left_null, 1)
            contribution = left_null[row, constraint] * offset_residual[row]
            value += contribution
            scale += abs(contribution)
        end
        push!(Main.CHECKS, abs(value) / max(1.0, scale))
        if abs(value) > 1e-9 * max(1.0, scale)
            throw(ArgumentError("inconsistent dependent states at t = $t"))
        end
    end
    return nothing
end

function project_rows!(J, C)
    if isempty(C) || size(C, 2) != size(J, 1)
        return
    end
    product = C * J
    CJ[] = max(CJ[], maximum(abs, product) / max(eps(), opnorm(C) * opnorm(J)))
    if PROJECT[]
        J .-= C' * ((C * C') \ product)
    end
end

@eval NuriODE function evaluate_jacobian!(jacobian::Matrix, work, problem, x, t, floor)
    Main.JTYPE[] = :dense
    evaluate_rhs!(work.base_rhs, work, problem, x, t)
    evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
    NuriCore.finite_difference_jacobian(evaluate, jacobian, work.trial, x, work.base_rhs; floor)
    C = Main.CUR_C[]
    if size(C, 2) == length(x) && !isempty(C)
        Main.DRIFT[] = max(Main.DRIFT[], maximum(abs, C * x) / max(eps(), Main.opnorm(C) * Main.norm(x)))
    end
    Main.project_rows!(jacobian, C)
    return nothing
end

@eval NuriODE function evaluate_jacobian!(jacobian::ColoredJacobian, work, problem, x, t, floor)
    Main.JTYPE[] = :colored
    matrix = jacobian.matrix
    evaluate_rhs!(work.base_rhs, work, problem, x, t)
    evaluate(trial) = evaluate_rhs!(work.rhs, work, problem, trial, t)
    NuriCore.colored_difference!(matrix, evaluate, x, work.base_rhs, jacobian.differences; floor)
    C = Main.CUR_C[]
    if size(C, 2) == length(x) && !isempty(C)
        Main.DRIFT[] = max(Main.DRIFT[], maximum(abs, C * x) / max(eps(), Main.opnorm(C) * Main.norm(x)))
        dense = Matrix(matrix)
        Main.project_rows!(dense, C)
        # 투영한 값을 희소 구조의 자리에만 쓴다 (구조 밖 값은 버리고 그 크기를 기록한다).
        rows = rowvals(matrix)
        values = nonzeros(matrix)
        for column in axes(matrix, 2), k in nzrange(matrix, column)
            values[k] = dense[rows[k], column]
            dense[rows[k], column] = 0.0
        end
        Main.LOST[] = max(Main.LOST[], maximum(abs, dense; init=0.0))
    end
    return nothing
end
const LOST = Ref(0.0)

const PROJECT_DELTA = Ref(false)
function project_vector!(v, C)
    if isempty(C) || size(C, 2) != length(v)
        return
    end
    v .-= C' * ((C * C') \ (C * v))
end
@eval NuriODE function newton_correction!(work, problem, t, step_s, leading)
    evaluate_rhs!(work.rhs, work, problem, work.x, t)
    for i in eachindex(work.x)
        work.residual[i] = -(leading * (work.x[i] - work.base[i]) + work.known[i] - step_s * work.rhs[i])
    end
    solve_newton!(work.correction, work.linear_system, work.residual)
    work.linear_solves += 1
    if Main.PROJECT_DELTA[]
        Main.project_vector!(work.correction, Main.CUR_C[])
    end
    for i in eachindex(work.x)
        work.x[i] += work.correction[i]
    end
    return nothing
end

function run_case(label, build, method)
    empty!(CHECKS); DRIFT[] = 0.0; CJ[] = 0.0; LOST[] = 0.0
    status = "ok"
    err = NaN
    try
        records, result = build(method)
        err = label[1]
    catch e
        status = sprint(showerror, e)[1:min(end, 60)]
    end
    return status, err
end

cases = (
    ("SL1", BDF, 3.1622776601683795e-5), ("SL1", NDF, 1e-4), ("SL1", NDF, 3.1622776601683795e-5),
    ("ST1", BDF, 1e-5), ("VE2", NDF, 1e-4),
    ("SL1", BDF, 1e-6), ("SL1", BDF, 1e-8), ("VE1", BDF, 1e-4),
)
for project in (false,)
    PROJECT[] = false
    PROJECT_DELTA[] = true
    println("==== projection = ", project)
    for (name, M, rtol) in cases
        empty!(CHECKS); DRIFT[] = 0.0; CJ[] = 0.0; LOST[] = 0.0
        method = M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        status = "ok"; err = NaN; nev = -1
        try
            records, result = gear_load_records(name, method)
            err = GearLoadFixtures.gear_relative_error(gear_load_reference(name), records)
            nev = length(result.events)
        catch e
            status = first(sprint(showerror, e), 50)
        end
        @printf("%s %s rtol=%.1e  %-50s err=%.3e ev=%d maxcheck=%.2e drift=%.2e CJ=%.2e lost=%.1e %s\n",
            name, M, rtol, status, err, nev, isempty(CHECKS) ? 0.0 : maximum(CHECKS), DRIFT[], CJ[], LOST[], JTYPE[])
    end
    for (name, M, rtol) in (("CD1", BDF, 1e-4), ("CD1", NDF, 1e-4), ("CD1", BDF, 1e-6))
        empty!(CHECKS); DRIFT[] = 0.0; CJ[] = 0.0; LOST[] = 0.0
        method = M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        records, result = gear_records(name, method)
        err = GearFixtures.gear_relative_error(GearFixtures.gear_reference(name), records)
        @printf("%s %s rtol=%.1e err=%.3e drift=%.2e CJ=%.2e lost=%.1e %s\n",
            name, M, rtol, err, DRIFT[], CJ[], LOST[], JTYPE[])
    end
end
