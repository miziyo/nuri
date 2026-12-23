# 작업 312c: Simplified Synchronous Machine C1, C2를 기준해와 PC Simscape 기록 (lib_electrical_311y_probe.m)에 비교한다.
module ElectricalSimplifiedSynchronousBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("simplified_synchronous_machine_fixtures.jl")
using .ElectricalSimplifiedSynchronousFixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 대 Simscape (R2026a): 관측 최대 3.5e-7 (C2).
const SIMSCAPE_LIMIT = 2e-6
# Nuri 대 기준해: 관측 최대 2.9e-9 (C1 DOPRI5).
const REFERENCE_LIMIT = 1e-7

@testset "312c Electrical Simplified Synchronous Machine" begin
    for name in SIMPLIFIED_SM_CASE_NAMES
        @testset "$name" begin
            path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_311y_$(SIMPLIFIED_SM_CSV_NAMES[name]).csv")
            data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
            # CSV 열: t, v_a, v_b, v_c, i_a, i_b, i_c, 토크 → (v_a, i_a, 토크).
            simscape_error = simplified_sm_relative_error(simplified_sm_reference(name, data[1, :]), data[[2, 5, 8], :])
            @printf("ELECTRICAL_SIMPLIFIED_SM %s simscape=%.3e\n", name, simscape_error)
            @test simscape_error <= SIMSCAPE_LIMIT
            case = SIMPLIFIED_SM_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = simplified_sm_reference(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(simplified_sm_case_system(name), make_method(); t_end=case.stop_s, n_steps=case.steps)
                error = simplified_sm_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_SIMPLIFIED_SM %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
            end
        end
    end
end

end
