# 작업 300: Simscape Electrical 수동 소자 모델 P1~P8을 기준해와 Simscape 기록에 비교한다.
module ElectricalPassivesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("passives_fixtures.jl")
using .ElectricalPassivesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 100
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 5.3e-10 (P8 BDF)의 약 20배.
# P1~P7은 닫힌 해이고 관측 오차가 1.5e-14 이하다.
const REFERENCE_LIMIT = 1e-8
# Simscape 한계: 블록 식이 같으면 두 풀이기 오차만 남는다.
const SIMSCAPE_LIMIT = 1e-5

# simscape_lib_electrical_passives.m이 PC에서 쓴 기록 (열: t, 출력). 없으면 nothing.
function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_passives_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "300 Electrical 수동 소자 P1~P8" begin
    for name in PASSIVE_CASE_NAMES
        @testset "$name" begin
            stop_s = PASSIVE_CASES[name].stop_s
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = passive_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = passive_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs["net"]
                reference_error = passive_relative_error(outputs, reference)
                @printf("ELECTRICAL_PASSIVES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = passive_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_PASSIVES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
