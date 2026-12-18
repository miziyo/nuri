# 작업 302b: Solar Cell, Battery 모델 S1, S2, B1, B2를 기준해와 Simscape 기록에 비교한다.
module ElectricalEnergySourcesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("energy_sources_fixtures.jl")
using .ElectricalEnergySourcesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 2.2e-10 (B2 BDF)의 약 50배. 태양 전지는 대수식이라 1e-14 이하다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_energy_sources_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "302b Electrical Solar Cell·Battery S1, S2, B1, B2" begin
    for name in ENERGY_CASE_NAMES
        @testset "$name" begin
            case = ENERGY_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = energy_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = energy_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = energy_relative_error(outputs, reference)
                @printf("ELECTRICAL_ENERGY_SOURCES %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = energy_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_ENERGY_SOURCES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
