# 작업 311k: Push-Pull Output 모델 U1·U2를 기준해와 Simscape 기록에 비교한다.
module ElectricalPushPullOutputBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("push_pull_output_fixtures.jl")
using .ElectricalPushPullOutputFixtures

# 입력 잘림 꺾임은 사건이 아니라서 DOPRI5가 그 위를 건너 걷는다 (최대 걸음을 줄여도 오차가 같다).
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 5.9e-9 (U1), BDF 8.0e-10 (U1)이고 한계는 그 약 2배다. 기준해는 출력 마디
# 식을 잘림 시각에서 끊어 DOPRI5 (rtol 1e-12)로 적분한 것이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1.2e-8, "BDF" => 1.6e-9)
const SIMSCAPE_LIMIT = 1e-4

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_push_pull_output_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311k Electrical Push-Pull Output U1-U2" begin
    for name in PUSH_PULL_CASE_NAMES
        @testset "$name" begin
            case = PUSH_PULL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = push_pull_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = push_pull_case_system(name)
            # 회로망 출력은 [v_J] (U1) 또는 [v_J, 외부 원천 전류] (U2)이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = push_pull_relative_error(outputs, reference)
                @printf("ELECTRICAL_PUSH_PULL_OUTPUT %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = push_pull_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_PUSH_PULL_OUTPUT %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
