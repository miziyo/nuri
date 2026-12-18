# 작업 200: Driveline 스프링·감쇠기 모델 S1~S12을 기준해와 Simscape 기록에 비교한다.
module DrivelineSpringsDampersBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("springs_dampers_fixtures.jl")
using .DrivelineSpringsDampersFixtures: CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 100
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 1.4e-7 (S1 BDF, 표의 꺾인 점)의 약 7배.
const REFERENCE_LIMIT = 1e-6
# Simscape 한계: 블록 식이 같으면 두 풀이기 오차만 남는다.
const SIMSCAPE_LIMIT = 1e-5

# simscape_lib_driveline_springs_dampers.m이 PC에서 쓴 기록 (열: t, 속도, 위치). 없으면 nothing.
function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_springs_dampers_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:3, :]
end

@testset "200 Driveline 스프링·감쇠기 S1~S12" begin
    for name in CASE_NAMES
        @testset "$name" begin
            stop_s = CASES[name].stop_s
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs["net"]
                reference_error = relative_error(outputs, reference)
                @printf("DRIVELINE_SPRINGS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = relative_error(outputs, simscape)
                    @printf("DRIVELINE_SPRINGS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
