# 작업 311c: Busbar, Busbar (DC), Cable and Connectors 모델 B1, D1, C1을 기준해와 Simscape 기록에 비교한다.
module ElectricalConnectorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("connectors_fixtures.jl")
using .ElectricalConnectorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차는 DOPRI5 9.7e-11 (C1), BDF 7.2e-10 (B1)이고 한계는 그 약
# 2배다. 기준해는 따로 쓴 연결표의 선형 회로 식을 행렬 지수로 푼 것이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 2e-10, "BDF" => 1.5e-9)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_connectors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311c Electrical Busbar, Busbar (DC), Cable and Connectors B1, D1, C1" begin
    for name in CONNECTOR_CASE_NAMES
        @testset "$name" begin
            case = CONNECTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = connector_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = connector_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = connector_relative_error(name, outputs, reference)
                @printf("ELECTRICAL_CONNECTORS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = connector_relative_error(name, outputs, simscape)
                    @printf("ELECTRICAL_CONNECTORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
