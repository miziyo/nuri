# 작업 301b: SPICE 다항식 제어 원천 모델 Q1을 기준해와 Simscape 기록에 비교한다.
module ElectricalPolynomialSourcesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("polynomial_sources_fixtures.jl")
using .ElectricalPolynomialSourcesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 200
# 기준해 한계: 대수식이라 관측 오차가 2.2e-16 (rtol 1e-10)이다. 반올림 여유를 둔다.
const REFERENCE_LIMIT = 1e-12
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_polynomial_sources_Q1.csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

function worst_error(result, reference)
    scales = max.(1.0, maximum(abs, reference; dims=2))
    return maximum(abs.(result .- reference) ./ scales)
end

@testset "301b SPICE 다항식 제어 원천 Q1" begin
    times_s = collect(range(0.0, POLYNOMIAL_STOP_S; length=RECORD_STEPS + 1))
    reference = polynomial_reference_outputs(times_s)
    simscape = simscape_outputs(times_s)
    system = polynomial_case_system()
    for (label, method_type) in METHODS
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(system, method; t_end=POLYNOMIAL_STOP_S, n_steps=RECORD_STEPS)
        outputs = result.outputs["net"]
        reference_error = worst_error(outputs, reference)
        @printf("ELECTRICAL_POLYNOMIAL Q1 %s reference=%.3e\n", label, reference_error)
        @test reference_error <= REFERENCE_LIMIT
        if simscape !== nothing
            simscape_error = worst_error(outputs, simscape)
            @printf("ELECTRICAL_POLYNOMIAL Q1 %s simscape=%.3e\n", label, simscape_error)
            @test simscape_error <= SIMSCAPE_LIMIT
        end
    end
end

end
