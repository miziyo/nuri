# 작업 312a: Synchronous Machine Model 2.1 (T1, T2), GENTPJ (J1, J2)를 기준해와 Simscape 기록에 비교한다.
module ElectricalSynchronousSubtransientBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("synchronous_machines_subtransient_fixtures.jl")
using .ElectricalSynchronousSubtransientFixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# Nuri 대 기준해: 관측 최대 4.0e-10 (J2 DOPRI5).
const REFERENCE_LIMIT = 1e-8
# Simscape 기록 (docs/problems/173, PC 측정). 관측 (312h): T1·T2·J1 최대 1.2e-10, J2 1.0e-6.
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_synchronous_machines_subtransient_$(name).csv")
    if !isfile(path)
        return nothing
    end
    records = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "312a Electrical 과도·차과도 동기 기계" begin
    for name in SUBTRANSIENT_CASE_NAMES
        @testset "$name" begin
            case = SUBTRANSIENT_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = subtransient_reference(name, times_s)
            simscape = simscape_outputs(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(subtransient_case_system(name), make_method(); t_end=case.stop_s,
                    n_steps=case.steps)
                error = subtransient_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_SYNCHRONOUS_SUBTRANSIENT %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = subtransient_relative_error(result.outputs["net"], simscape)
                    @printf("ELECTRICAL_SYNCHRONOUS_SUBTRANSIENT %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
