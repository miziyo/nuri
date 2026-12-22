# 작업 209: Driveline 엔진 부품 모델 G1~G7를 기준해와 Simscape 기록에 비교한다.
module DrivelineEnginePartsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("engine_parts_fixtures.jl")
using .DrivelineEnginePartsFixtures: CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 100
# 기준해 한계: 손으로 세운 식과 블록의 차이는 풀이기 오차만 남는다.
const REFERENCE_LIMIT = 3e-7
# Simscape 한계: 유연성 매개변수를 같게 둔 모델에서 두 풀이기 오차만 남는다.
const SIMSCAPE_LIMIT = 1e-5

# simscape_lib_driveline_engine_parts.m이 PC에서 쓴 기록 (열: t, 출력들). 없으면 nothing.
function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_engine_parts_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "209 Driveline 엔진 부품 G1~G7" begin
    for name in CASE_NAMES
        @testset "$name" begin
            stop_s = CASES[name].stop_s
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = case_system(name)
            for (label, method_type) in METHODS
                tolerance = get(CASES[name], :tolerance, 1e-10)
                method = method_type(; relative_tolerance=tolerance, absolute_tolerance=1e-3 * tolerance)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs[CASES[name].block]
                reference_error = relative_error(outputs, reference)
                @printf("DRIVELINE_ENGINE_PARTS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= get(CASES[name], :limit, REFERENCE_LIMIT)
                if simscape !== nothing
                    simscape_error = relative_error(outputs, simscape)
                    @printf("DRIVELINE_ENGINE_PARTS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
