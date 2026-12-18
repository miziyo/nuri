# 작업 303b: 전기-열 변환기와 Strain Gauge 모델 T1~T5를 기준해와 Simscape 기록에 비교한다.
module ElectricalElectrothermalBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("electrothermal_transducers_fixtures.jl")
using .ElectricalElectrothermalFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 2.2e-8 (T2 BDF, PTC가 T_c를 지나는 꺾인 곳)의 약 5배.
# T3, T5는 닫힌 식이라 2e-14 이하다.
const REFERENCE_LIMIT = 1e-7
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_electrothermal_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "303b Electrical 전기-열 변환기 T1~T5" begin
    for name in ELECTROTHERMAL_CASE_NAMES
        @testset "$name" begin
            case = ELECTROTHERMAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = electrothermal_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = electrothermal_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = electrothermal_relative_error(outputs, reference)
                @printf("ELECTRICAL_ELECTROTHERMAL %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = electrothermal_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_ELECTROTHERMAL %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
