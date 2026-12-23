# 작업 311d: Buck·Boost·Buck-Boost Converter 모델 K1~K5를 기준해와 Simscape 기록에 비교한다.
module ElectricalDCDCConvertersBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("dc_dc_converters_fixtures.jl")
using .ElectricalDCDCConverterFixtures

# DOPRI5는 최대 걸음을 10 µs (스위칭 주기 100 µs의 1/10)로 둔다. 걸음이 크면 한 걸음 안에서 켜졌다 꺼지는 보호
# 다이오드 사건을 놓친다 (K5 제한 없음 9e-2, 10 µs 1.4e-11).
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12,
    maximum_step_s=1e-5)), ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 6.7e-11 (K2), BDF 4.8e-9 (K4)이고 한계는 그 약 2배다. 기준해는 따로 쓴
# 연결표의 구간 아핀 식을 행렬 지수로 풀고 다이오드 사건을 이분법으로 찾은 것이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1.5e-10, "BDF" => 1e-8)
# Simscape 기록 (R2026a, PC, benchmarks/matlab/lib_electrical_converters_simscape.m): Simscape 관측 최대 7.8e-9 (K4), 한계는 그 약 2배다.
const SIMSCAPE_LIMIT = 2e-8

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_dc_dc_converters_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311d Electrical Buck, Boost, Buck-Boost Converter K1-K5" begin
    for name in CONVERTER_CASE_NAMES
        @testset "$name" begin
            case = CONVERTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = converter_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = converter_case_system(name)
            # 회로망 출력은 [원천 전류, 출력 전압]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = converter_relative_error(outputs, reference)
                @printf("ELECTRICAL_DC_DC_CONVERTERS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = converter_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_DC_DC_CONVERTERS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
