# V1의 기준해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/vector_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "vector_fixtures.jl"))
using .VectorFixtures

const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

# 026과 같이 한 묶음을 0.1 s 이상 재고 7회 중 뒤 5회의 평균을 구한다.
function timed_vector_solve(method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            simulate(build_v1(), method; t_end=V1_STOP_S, n_steps=V1_STEPS)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_vector_point(solver, method, rtol, reference)
    try
        result = simulate(build_v1(), method; t_end=V1_STOP_S, n_steps=V1_STEPS)
        scd = -log10(vector_relative_error(v1_outputs(result), reference))
        elapsed_s = timed_vector_solve(method)
        # 사건이 없는 V1의 simulate는 통계를 반환하지 않으므로 통계 열은 0이다.
        return scd, elapsed_s
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "V1 %s %.1e: %s\n", solver, rtol, sprint(showerror, exception))
        return NaN, NaN
    end
end

function vector_work_precision(output_path)
    reference = vector_reference().outputs
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for (solver, method_type) in METHODS
            for grid_index in 4:2:48
                rtol = 10.0^(-(3 + grid_index / 4))
                atol = 1e-3 * rtol
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                scd, elapsed_s = measure_vector_point(solver, method, rtol, reference)
                @printf(io, "V1,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", solver, rtol, atol, scd, elapsed_s)
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: vector_work_precision.jl <results.csv>"))
end
vector_work_precision(only(ARGS))
