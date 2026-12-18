# 작업 310f: 3상 가변 부하 모델 V1~V3을 기준해와 Simscape 기록에 비교한다.
module ElectricalVariableLoadsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("variable_loads_fixtures.jl")
using .ElectricalVariableLoadsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 닫힌 식 (V1, V2)과 DOPRI5 rtol 1e-12 (V3). 관측 최대 1.2e-9 (V3 DOPRI5)의 약 8배.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_variable_loads_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310f Electrical 3상 가변 부하 V1~V3" begin
    for name in VARIABLE_LOAD_CASE_NAMES
        @testset "$name" begin
            case = VARIABLE_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = variable_load_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = variable_load_case_system(name)
            # 회로망 출력은 [선 a 전류, 선 b 전류]다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = variable_load_relative_error(outputs, reference)
                @printf("ELECTRICAL_VARIABLE_LOADS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = variable_load_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_VARIABLE_LOADS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
