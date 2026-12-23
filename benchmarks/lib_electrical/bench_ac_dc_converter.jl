# 작업 311i: AC-DC Converter (Three-Phase) 모델 A1·A2를 기준해와 Simscape 기록에 비교한다.
module ElectricalACDCConverterBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("ac_dc_converter_fixtures.jl")
using .ElectricalACDCConverterFixtures

# 스위칭이 없는 평균 모델이라 걸음 제한이 필요 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 1.0e-11 (A1), BDF 2.5e-10 (A1)이고 한계는 그 약 2배다. 기준해는 닫힌 식이다
# (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 2e-11, "BDF" => 5e-10)
# Simscape (R2026a) 기록 (PC): 관측 최대 2.5e-10 (A1 BDF).
const SIMSCAPE_LIMIT = 5e-10

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_ac_dc_converter_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311i Electrical AC-DC Converter (Three-Phase) A1-A2" begin
    for name in ACDC_CASE_NAMES
        @testset "$name" begin
            case = ACDC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = acdc_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = acdc_case_system(name)
            # 회로망 출력은 [a상 전류, V_DC, 부하 전류]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = acdc_relative_error(outputs, reference)
                @printf("ELECTRICAL_AC_DC_CONVERTER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = acdc_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_AC_DC_CONVERTER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
