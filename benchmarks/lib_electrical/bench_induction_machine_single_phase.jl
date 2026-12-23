# 작업 312b: Induction Machine (Single-Phase) U1~U3을 기준해와 Simscape 기록에 비교한다.
module ElectricalSinglePhaseInductionBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("induction_machine_single_phase_fixtures.jl")
using .ElectricalSinglePhaseInductionFixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# Nuri 대 기준해: 관측 최대 1.8e-9 (U1 BDF).
const REFERENCE_LIMIT = 1e-7
# Simscape 기록 (docs/problems/173, PC 측정). 열은 기준해와 같은 두 출력이다. 관측 (312h): 최대 1.8e-9 (U1 DOPRI5).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_induction_machine_single_phase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    records = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "312b Electrical Induction Machine (Single-Phase)" begin
    for name in SINGLE_PHASE_CASE_NAMES
        @testset "$name" begin
            case = SINGLE_PHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = single_phase_reference(name, times_s)
            simscape = simscape_outputs(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(single_phase_case_system(name), make_method(); t_end=case.stop_s,
                    n_steps=case.steps)
                error = single_phase_relative_error(result.outputs["net"][1:2, :], reference)
                @printf("ELECTRICAL_SINGLE_PHASE_INDUCTION %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = single_phase_relative_error(result.outputs["net"][1:2, :], simscape)
                    @printf("ELECTRICAL_SINGLE_PHASE_INDUCTION %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
