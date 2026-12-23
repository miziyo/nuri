# 작업 310m: Switched Reluctance Machine 모델 S1~S3을 기준해와 Simscape 기록에 비교한다.
module ElectricalSwitchedReluctanceBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("switched_reluctance_fixtures.jl")
using .ElectricalSwitchedReluctanceFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 따로 쓴 상태 식의 DOPRI5 rtol 1e-12. 관측 최대 1.04e-8 (S1 BDF)의 약 5배.
const REFERENCE_LIMIT = 5e-8
# Simscape 한계 (R2026a, 정확도 점검 170의 CSV): 음 전류를 Simscape처럼 이어 쓴 뒤 관측 최대 9.5e-9 (S1 BDF).
const SIMSCAPE_LIMIT = 1e-7

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_switched_reluctance_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310m Electrical Switched Reluctance Machine S1~S3" begin
    for name in SRM_CASE_NAMES
        @testset "$name" begin
            case = SRM_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = srm_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = srm_case_system(name)
            # 회로망 출력 중 [i_a, i_b, ω, θ] 행을 쓴다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][srm_output_rows(size(result.outputs["net"], 1)), :]
                reference_error = srm_relative_error(outputs, reference)
                @printf("ELECTRICAL_SRM %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = srm_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SRM %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
