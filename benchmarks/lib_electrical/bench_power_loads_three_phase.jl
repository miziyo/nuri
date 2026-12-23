# 작업 311j: Constant Power Load·Dynamic Load (Three-Phase) 모델 P1~P3를 기준해와 Simscape 기록에 비교한다.
module ElectricalPowerLoadsThreePhaseBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("power_loads_three_phase_fixtures.jl")
using .ElectricalPowerLoadsThreePhaseFixtures

# 스위칭이 없는 행동 모델이라 걸음 제한이 필요 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 1.5e-11 (P3), BDF 8.4e-10 (P3)이고 한계는 그 약 2배다. 기준해는 닫힌 식이다
# (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 3e-11, "BDF" => 1.7e-9)
# Simscape (R2026a) 기록 (PC): 관측 최대 8.4e-10 (P3 BDF). 최소 전압 아래 일정 임피던스 식까지 같다.
const SIMSCAPE_LIMIT = 1.7e-9

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_power_loads_three_phase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311j Electrical Power Loads (Three-Phase) P1-P3" begin
    for name in POWER_LOAD_CASE_NAMES
        @testset "$name" begin
            case = POWER_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = power_load_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = power_load_case_system(name)
            # 회로망 출력은 [a상 전류, b상 전류]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = power_load_relative_error(outputs, reference)
                @printf("ELECTRICAL_POWER_LOADS_THREE_PHASE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = power_load_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_POWER_LOADS_THREE_PHASE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
