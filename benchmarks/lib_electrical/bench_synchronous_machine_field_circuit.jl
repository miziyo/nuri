# 작업 312k: Synchronous Machine Field Circuit F1 (SI)·F2 (pu)를 기준해와 Simscape 기록에 비교한다.
module ElectricalFieldCircuitBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("synchronous_machine_field_circuit_fixtures.jl")
using .ElectricalFieldCircuitFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312k_$(FIELD_CASES[name].record).csv")
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
    # 열: t, I_fd 출력, 계자 전압, 계자 전류.
    return rows[1, :], rows[2:4, :]
end

@testset "312k Electrical Synchronous Machine Field Circuit" begin
    for name in sort(collect(keys(FIELD_CASES)))
        @testset "$name" begin
            times_s, simscape = simscape_outputs(name)
            reference = field_reference_outputs(name, times_s)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(field_case_system(name), method; t_end=last(times_s), n_steps=length(times_s) - 1)
                outputs = result.outputs["net"]
                reference_error = field_relative_error(outputs, reference)
                simscape_error = field_relative_error(outputs, simscape)
                @printf("ELECTRICAL_FIELD_CIRCUIT %s %s reference=%.3e simscape=%.3e\n", name, label, reference_error,
                    simscape_error)
                @test reference_error <= REFERENCE_LIMIT
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
end

end
