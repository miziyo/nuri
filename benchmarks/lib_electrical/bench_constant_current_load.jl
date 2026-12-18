# 작업 310n: Constant Current Load (Three-Phase) 모델 C1~C3을 기준해와 Simscape 기록에 비교한다.
module ElectricalConstantCurrentLoadBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("constant_current_load_fixtures.jl")
using .ElectricalConstantCurrentLoadFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 기록 점마다 따로 푼 Newton (잔차 1e-12 A). 관측 최대 3.5e-14 (C3). 상태가 없어 풀이기 허용 오차와 무관하다.
const REFERENCE_LIMIT = 1e-10
# Simscape 한계: 표 보간과 상태 식이 같으면 풀이기 허용 오차 수준이어야 한다 (CSV 아직 없음).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_constant_current_load_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310n Electrical Constant Current Load C1~C3" begin
    for name in CURRENT_LOAD_CASE_NAMES
        @testset "$name" begin
            case = CURRENT_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = current_load_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = current_load_case_system(name)
            # 회로망 출력은 [i_a, i_b]다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = current_load_relative_error(outputs, reference)
                @printf("ELECTRICAL_CURRENT_LOAD %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = current_load_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_CURRENT_LOAD %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
