# 작업 310a: 평균값 DC-DC 변환기, 정류기, 인버터 모델 D1~D4, R1, I1~I2을 기준해와 Simscape 기록에 비교한다.
module ElectricalAverageConvertersBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("average_converters_fixtures.jl")
using .ElectricalAverageConvertersFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 (대수) 기준해. rtol 1e-10에서 관측한 최대 오차 (보고서 305c)보다 큰 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_average_converters_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310a Electrical Average-Value DC-DC·Rectifier·Inverter" begin
    for name in AVERAGE_CONVERTER_CASE_NAMES
        @testset "$name" begin
            case = AVERAGE_CONVERTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = average_converter_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = average_converter_case_system(name)
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = average_converter_relative_error(outputs, reference)
                @printf("ELECTRICAL_AVERAGE_CONVERTERS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = average_converter_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_AVERAGE_CONVERTERS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
