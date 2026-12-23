# 작업 310x: Passive Harmonic Filter (Three-Phase) 모델 S1, D1, H1, N1을 기준해와 Simscape 기록에 비교한다.
module ElectricalPassiveHarmonicFilterBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("passive_harmonic_filter_fixtures.jl")
using .ElectricalPassiveHarmonicFilterFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차는 DOPRI5 2.2e-7 (D1), BDF 4.7e-9 (N1)이다 (312h).
# 한계는 그 약 2배다. 기준해는 따로 쓴 R·L·C 연결표의 선형 회로 식을 행렬 지수로 푼 것이다 (fixture 주석). 기생 값
# (1e-6 S, 1e-4 Ω)과 원천 누설 1e-4 S 때문에 마디 행렬 조건수가 커서 기준해 행렬은 BigFloat로 만든다.
const REFERENCE_LIMITS = Dict("DOPRI5" => 5e-7, "BDF" => 2e-7)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_passive_harmonic_filter_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310x Electrical Passive Harmonic Filter (Three-Phase) S1, D1, H1, N1" begin
    for name in FILTER_CASE_NAMES
        @testset "$name" begin
            case = FILTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = filter_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = filter_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = filter_relative_error(outputs, reference)
                @printf("ELECTRICAL_HARMONIC_FILTER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = filter_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_HARMONIC_FILTER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
