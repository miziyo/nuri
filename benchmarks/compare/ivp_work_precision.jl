# IVP Test Set의 정확도, 작업량과 반복 실행 시간을 CSV로 기록한다.

include("work_precision.jl")
include(joinpath(@__DIR__, "..", "ivp_testset_problems.jl"))

function write_ivp_rows(file, entry, method_type, variable_order, variant)
    points = Tuple{Float64, Float64}[]
    for grid_index in entry.grid
        rtol, atol = ivp_tolerances(entry, grid_index)
        method = method_type(; variable_order, relative_tolerance=rtol, absolute_tolerance=atol)
        solution, elapsed_s = measure_work_precision(() -> solve_ode(entry.problem, method))
        scd, mescd = ivp_accuracy(solution, entry.exact, rtol, atol)
        stats = solution.statistics
        @printf(file, "%s,%s,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n",
            entry.name, variant, rtol, atol, scd, mescd, stats.steps, stats.failed_steps,
            stats.rhs_evaluations, stats.jacobian_evaluations, stats.lu_factorizations,
            stats.linear_solves, elapsed_s)
        push!(points, (scd, elapsed_s))
    end
    return points
end

function compare_ivp_benchmarks()
    references = read_ivp_matlab_reference()
    output_path = joinpath(@__DIR__, "..", "data", "nuri_bdf_ivp_testset.csv")
    results = open(output_path, "w") do file
        println(file, "problem,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s")
        return map(ivp_testset_problems()) do entry
            bdf = write_ivp_rows(file, entry, BDF, true, "nuri_bdf")
            write_ivp_rows(file, entry, BDF, false, "nuri_bdf5")
            ndf = write_ivp_rows(file, entry, NDF, true, "nuri_ndf")
            matlab = filter(row -> row.name == entry.name, references)
            return compare_work_precision(entry.name, length(entry.problem.x0), bdf, ndf, matlab)
        end
    end
    print_work_precision_tables("BDF IVP", results)
    println("BDF IVP 작업량-정밀도 CSV 저장: ", normpath(output_path))
    return nothing
end

compare_ivp_benchmarks()
