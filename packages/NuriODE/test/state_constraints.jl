# Jacobian의 상태 제약 투영과 사건 재시작 뒤의 불변량을 검증한다.

using SparseArrays: sparse

function invariant_rhs!(dx, x, t)
    coupling = -10 * (x[1] - x[2]) + cos(3 * t)
    dx[1] = coupling
    dx[2] = -coupling
    dx[3] = x[1] - x[3]
    return nothing
end

function invariant_problem(perturbation; state_constraints=nothing, jacobian_pattern=nothing)
    function jacobian!(jacobian, x, t)
        fill!(jacobian, 0.0)
        jacobian[1, 1] = -10 + perturbation
        jacobian[1, 2] = 10
        jacobian[2, 1] = 10
        jacobian[2, 2] = -10
        jacobian[3, 1] = 1
        jacobian[3, 3] = -1
        return nothing
    end
    return ODEProblem(invariant_rhs!, [1.0, 0.25, 0.0], (0.0, 5.0);
        jacobian!, jacobian_pattern, state_constraints)
end

function invariant_drift(solution)
    return maximum(abs, solution.x[1, :] + solution.x[2, :] .- 1.25)
end

function allocated_projection_bytes(work, problem)
    NuriODE.project_state_constraints!(work.jacobian, work, problem)
    return @allocated NuriODE.project_state_constraints!(work.jacobian, work, problem)
end

@testset "BDF·NDF 상태 제약 투영" begin
    constraint_rows = [1.0 1.0 0.0]
    constraints = () -> constraint_rows
    pattern = sparse(ones(3, 3))
    for (method_type, rtol, steps) in ((BDF, 1e-4, 81), (NDF, 1e-4, 78), (BDF, 1e-8, 296))
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        for jacobian_pattern in (nothing, pattern)
            perturbed = invariant_problem(0.5; state_constraints=constraints, jacobian_pattern)
            @test invariant_drift(solve_ode(perturbed, method)) <= 1e-13
        end
        exact = solve_ode(invariant_problem(0.0), method)
        projected = solve_ode(invariant_problem(0.0; state_constraints=constraints), method)
        @test exact.statistics.steps == projected.statistics.steps == steps
        @test maximum(abs, exact.t - projected.t) <= 1e-14
        @test maximum(abs, exact.x - projected.x) <= 1e-14
    end
    rtol = 1e-4
    method = BDF(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
    baseline = solve_ode(invariant_problem(0.5), method)
    @test invariant_drift(baseline) >= 1e-7
    @test isequal(solve_ode(invariant_problem(0.5; state_constraints=() -> nothing), method).x, baseline.x)
    @test isequal(solve_ode(invariant_problem(0.5; state_constraints=() -> zeros(0, 3)), method).x, baseline.x)
    @test_throws ArgumentError("state_constraints must return a matrix with N columns") solve_ode(
        invariant_problem(0.5; state_constraints=() -> [1.0 1.0]), method)
    @test_throws ArgumentError("state_constraints rows must be linearly independent") solve_ode(
        invariant_problem(0.5; state_constraints=() -> [1.0 1.0 0.0; 2.0 2.0 0.0]), method)

    function guards!(values, x, t)
        values[1] = x[3] - 0.3
        return nothing
    end
    events = StateEvents(guards!, [1]; affect! = (x, t, indices) -> nothing)
    problem = invariant_problem(0.5; state_constraints=constraints)
    solution = solve_events(EventProblem(problem, events), method)
    @test solution.restarts == 1
    @test solution.t[end] == last(problem.t_span)
    @test invariant_drift(solution) <= 1e-13

    for jacobian_pattern in (nothing, pattern)
        problem = invariant_problem(0.5; state_constraints=constraints, jacobian_pattern)
        integrator = NuriODE.BDFIntegrator(problem, method)
        @test allocated_projection_bytes(integrator.work, problem) == 0
    end

    dopri5 = DormandPrince()
    constrained = invariant_problem(0.5; state_constraints=() -> error("DOPRI5 called state_constraints"))
    @test solve_ode(constrained, dopri5) == solve_ode(invariant_problem(0.5), dopri5)
end
