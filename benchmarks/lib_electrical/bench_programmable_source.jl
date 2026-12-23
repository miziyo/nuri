# 작업 310u: Programmable Voltage Source (단상, 3상) 모델 S1, S2, T1, T2을 기준해와 Simscape 기록에 비교한다.
module ElectricalProgrammableSourceBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("programmable_source_fixtures.jl")
using .ElectricalProgrammableSourceFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차 3.8e-9 (T1 DOPRI5)의 약 2배. 기준해는 따로 쓴 원천 식과
# RL 부하 식을 DOPRI5 rtol 1e-12로 푼 것이다 (fixture 주석).
const REFERENCE_LIMIT = 8e-9
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_programmable_source_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310u Electrical Programmable Voltage Source S1, S2, T1, T2" begin
    for name in PROGRAMMABLE_CASE_NAMES
        @testset "$name" begin
            case = PROGRAMMABLE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = programmable_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = programmable_case_system(name)
            # 회로망 출력은 단상 [전류, 전압], 3상 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = programmable_relative_error(outputs, reference)
                @printf("ELECTRICAL_PROGRAMMABLE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = programmable_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_PROGRAMMABLE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
