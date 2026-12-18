# 작업 306b: 3상 원천, RLC·부하, 연결 블록 모델 T1~T6을 기준해와 Simscape 기록에 비교한다.
module ElectricalThreePhaseBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("three_phase_fixtures.jl")
using .ElectricalThreePhaseFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 9.1e-10 (T1 BDF)의 약 10배. 기준해는 DOPRI5 rtol 1e-12다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_three_phase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "306b Electrical 3상 원천·부하·연결 T1~T6" begin
    for name in THREE_PHASE_CASE_NAMES
        @testset "$name" begin
            case = THREE_PHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = three_phase_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = three_phase_case_system(name)
            rows = 1:3
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = three_phase_relative_error(outputs, reference)
                @printf("ELECTRICAL_THREE_PHASE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = three_phase_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_THREE_PHASE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
