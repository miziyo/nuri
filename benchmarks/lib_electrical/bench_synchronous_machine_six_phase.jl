# 작업 312i: Synchronous Machine (Six-Phase) S1, S2를 기준해와 Simscape 기록에 비교한다.
module ElectricalSynchronousSixPhaseBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("synchronous_machine_six_phase_fixtures.jl")
using .ElectricalSynchronousSixPhaseFixtures

# 고정자 시간 상수 (≈ 0.1 ms)와 계자 시간 상수 (≈ 2 s)가 멀어 BDF로 푼다.
const METHODS = (("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),)
# Nuri 대 기준해: 관측 최대 (312i 문서).
const REFERENCE_LIMIT = 1e-7
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_synchronous_machine_six_phase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    records = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "312i Electrical Synchronous Machine (Six-Phase)" begin
    for name in SIX_PHASE_CASE_NAMES
        @testset "$name" begin
            case = SIX_PHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = six_phase_reference(name, times_s)
            simscape = simscape_outputs(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(six_phase_case_system(name), make_method(); t_end=case.stop_s, n_steps=case.steps)
                error = six_phase_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_SIX_PHASE %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = six_phase_relative_error(result.outputs["net"], simscape)
                    @printf("ELECTRICAL_SIX_PHASE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
