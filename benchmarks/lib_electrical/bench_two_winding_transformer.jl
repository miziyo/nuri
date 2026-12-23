# 작업 311p: Two-Winding Transformer (Three-Phase) X1~X4를 기준해와 Simscape 기록에 비교한다.
module ElectricalTwoWindingTransformerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("two_winding_transformer_fixtures.jl")
using .ElectricalTwoWindingTransformerFixtures

# 선형 회로망이고 사건이 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 X1·X3·X4 4.6e-8 (두 방법 같음), X2 2.7e-15다. X1·X3·X4 기준해는 인덕턴스 행렬
# (조건수 약 3e8: 누설 0.02 pu, 맴돌이 고리 1회)를 풀어 반올림이 1e-8 크기로 커진다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-7, "BDF" => 1e-7)
# Simscape (R2026a) 기록과 기준해의 차이는 X1 3.8e-10, X2 4.5e-15, X3 1.7e-8, X4 2.8e-10이다 (PC 실행, 시작 자속·전류 0).
# 한계는 Nuri 적분 오차 (4e-8)를 더한 값이다.
const SIMSCAPE_LIMIT = 1e-7

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_two_winding_transformer_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311p Electrical Two-Winding Transformer X1-X4" begin
    for name in TWO_WINDING_CASE_NAMES
        @testset "$name" begin
            case = TWO_WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = two_winding_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = two_winding_case_system(name)
            # 회로망 출력은 [i_a1, i_b1, i_c1, v_a2, v_b2, v_c2]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = two_winding_relative_error(outputs, reference)
                @printf("ELECTRICAL_TWO_WINDING_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = two_winding_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_TWO_WINDING_TRANSFORMER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
