# 작업 303c: 광전 소자와 Pressure Transducer 모델 O1~O3를 기준해와 Simscape 기록에 비교한다.
module ElectricalOptoelectronicsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("optoelectronics_fixtures.jl")
using .ElectricalOptoelectronicsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 1.1e-9 (O3 BDF, 대역폭 필터)의 약 10배.
# O1, O2는 대수식이라 3.2e-13 이하다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_optoelectronics_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "303c Electrical 광전 소자·압력 변환기 O1~O3" begin
    for name in OPTO_CASE_NAMES
        @testset "$name" begin
            case = OPTO_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = opto_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = opto_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = opto_relative_error(outputs, reference)
                @printf("ELECTRICAL_OPTOELECTRONICS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = opto_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_OPTOELECTRONICS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
