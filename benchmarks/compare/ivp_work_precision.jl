# IVP Test Set의 정확도, 작업량과 반복 실행 시간을 CSV로 기록한다.

using Printf: @printf

include(joinpath(@__DIR__, "..", "ivp_testset_problems.jl"))

function measure_ivp(problem, method)
    # 같은 문제를 한 번 풀어 컴파일한 뒤 열 번의 시간을 잰다.
    solution = solve_ode(problem, method)
    elapsed_s = Vector{Float64}(undef, 10)
    for i in eachindex(elapsed_s)
        elapsed_s[i] = @elapsed solve_ode(problem, method)
    end
    sort!(elapsed_s)
    # 최솟값과 최댓값을 제외한 여덟 값의 중앙값이다.
    trimmed_s = view(elapsed_s, 2:9)
    return solution, (trimmed_s[4] + trimmed_s[5]) / 2
end

function write_ivp_rows(file, entry, variable_order)
    variant = variable_order ? "nuri_bdf" : "nuri_bdf5"
    for grid_index in entry.grid
        rtol, atol = ivp_tolerances(entry, grid_index)
        method = BDF(; variable_order, relative_tolerance=rtol, absolute_tolerance=atol)
        solution, elapsed_s = measure_ivp(entry.problem, method)
        scd, mescd = ivp_accuracy(solution, entry.exact, rtol, atol)
        stats = solution.statistics
        @printf(file, "%s,%s,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n",
            entry.name, variant, rtol, atol, scd, mescd, stats.steps, stats.failed_steps,
            stats.rhs_evaluations, stats.jacobian_evaluations, stats.lu_factorizations,
            stats.linear_solves, elapsed_s)
    end
    return nothing
end

output_path = joinpath(@__DIR__, "..", "data", "nuri_bdf_ivp_testset.csv")
open(output_path, "w") do file
    println(file, "problem,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s")
    for entry in ivp_testset_problems()
        write_ivp_rows(file, entry, true)
        write_ivp_rows(file, entry, false)
    end
end
println("BDF 작업량-정밀도 CSV 저장: ", normpath(output_path))
