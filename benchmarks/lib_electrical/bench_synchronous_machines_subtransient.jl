# 작업 312a: Synchronous Machine Model 2.1 (T1, T2), GENTPJ (J1, J2)를 기준해에 비교한다.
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

@testset "312a Electrical 과도·차과도 동기 기계" begin
    for name in SUBTRANSIENT_CASE_NAMES
        @testset "$name" begin
            case = SUBTRANSIENT_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = subtransient_reference(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(subtransient_case_system(name), make_method(); t_end=case.stop_s,
                    n_steps=case.steps)
                error = subtransient_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_SYNCHRONOUS_SUBTRANSIENT %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
            end
        end
    end
end

end
