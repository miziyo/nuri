# 작업 311h: Bidirectional DC-DC Converter 모델 B1~B3를 기준해와 Simscape 기록에 비교한다.
module ElectricalBidirectionalDCDCBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("bidirectional_dc_dc_fixtures.jl")
using .ElectricalBidirectionalDCDCFixtures

# DOPRI5 최대 걸음은 10 µs (스위칭 주기의 1/10, 311d와 같은 까닭: 짧은 다이오드 사건을 놓치지 않게).
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12,
    maximum_step_s=1e-5)), ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 2.9e-11 (B3), BDF 2.7e-9 (B3)이고 한계는 그 약 2배다. 기준해는 311f와 같은
# 연결표 엔진 (구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법)이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 6e-11, "BDF" => 5.5e-9)
const SIMSCAPE_LIMIT = 1e-4

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_bidirectional_dc_dc_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311h Electrical Bidirectional DC-DC Converter B1-B3" begin
    for name in BIDIRECTIONAL_CASE_NAMES
        @testset "$name" begin
            case = BIDIRECTIONAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = bidirectional_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = bidirectional_case_system(name)
            # 회로망 출력은 [원천 전류, 출력 전압]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = bidirectional_relative_error(outputs, reference)
                @printf("ELECTRICAL_BIDIRECTIONAL_DC_DC %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = bidirectional_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_BIDIRECTIONAL_DC_DC %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
