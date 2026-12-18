# 작업 305d: OTA, VCO, Controlled PWM Voltage 모델 O1~O2, V1~V3, P1~P3을 기준해와 Simscape 기록에 비교한다.
module ElectricalSignalICsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("signal_ics_fixtures.jl")
using .ElectricalSignalICsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 기준해. rtol 1e-10에서 관측한 최대 오차 (보고서 305c)보다 큰 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_signal_ics_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "305d Electrical OTA·VCO·Controlled PWM Voltage" begin
    for name in SIGNAL_IC_CASE_NAMES
        @testset "$name" begin
            case = SIGNAL_IC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = signal_ic_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = signal_ic_case_system(name)
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=case.absolute_tolerance)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = signal_ic_relative_error(outputs, reference)
                @printf("ELECTRICAL_SIGNAL_ICS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = signal_ic_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SIGNAL_ICS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
