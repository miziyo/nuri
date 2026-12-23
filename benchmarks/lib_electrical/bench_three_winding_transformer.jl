# 작업 311q: Three-Winding Transformer (Three-Phase) W1~W3를 기준해와 Simscape 기록에 비교한다.
module ElectricalThreeWindingTransformerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("three_winding_transformer_fixtures.jl")
using .ElectricalThreeWindingTransformerFixtures

# 선형 회로망이고 사건이 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 6.1e-8, BDF 2.9e-8이다 (2권선과 같이 인덕턴스 행렬 반올림, 1e-8 크기).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-7, "BDF" => 1e-7)
# Simscape (R2026a) 기록 대비 Nuri 오차는 DOPRI5 6.1e-8, BDF 2.8e-8 이하다 (PC 실행, 누설 사슬 꼴 확인).
const SIMSCAPE_LIMIT = 1e-7

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_three_winding_transformer_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311q Electrical Three-Winding Transformer W1-W3" begin
    for name in THREE_WINDING_CASE_NAMES
        @testset "$name" begin
            case = THREE_WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = three_winding_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = three_winding_case_system(name)
            # 회로망 출력은 [i_a1, i_b1, i_c1, v_a2, v_b2, v_c2, v_a3, v_b3, v_c3]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = three_winding_relative_error(outputs, reference)
                @printf("ELECTRICAL_THREE_WINDING_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = three_winding_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_THREE_WINDING_TRANSFORMER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
