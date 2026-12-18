# 작업 307a: Crystal, Supercapacitor, Diffusion Resistor 모델 X1~X2, S1~S2, D1~D2을 기준해와 Simscape 기록에 비교한다.
module ElectricalSpecialPassivesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("special_passives_fixtures.jl")
using .ElectricalSpecialPassivesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 또는 rtol 1e-12 기준해. Crystal BDF 한계는 fixtures의 bdf_limit. rtol 1e-10에서 관측한 최대 오차 (보고서 305c)보다 큰 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_special_passives_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "307a Electrical Crystal·Supercapacitor·Diffusion Resistor" begin
    for name in SPECIAL_PASSIVE_CASE_NAMES
        @testset "$name" begin
            case = SPECIAL_PASSIVE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = special_passive_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = special_passive_case_system(name)
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = special_passive_relative_error(outputs, reference)
                @printf("ELECTRICAL_SPECIAL_PASSIVES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= (label == "BDF" ? case.bdf_limit : REFERENCE_LIMIT)
                if simscape !== nothing
                    simscape_error = special_passive_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SPECIAL_PASSIVES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
