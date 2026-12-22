# 작업 310y: Wind Turbine (Mechanical) 모델 W1, I1을 기준해와 Simscape 기록에 비교한다.
module ElectricalWindTurbineBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("wind_turbine_fixtures.jl")
using .ElectricalWindTurbineFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차 3.4e-9 (W1 DOPRI5 각)의 약 2배. 기준해는 따로 쓴 축 식을
# DOPRI5 rtol 1e-12로 푼 것이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 7e-9, "BDF" => 7e-9)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_wind_turbine_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310y Electrical Wind Turbine (Mechanical) W1, I1" begin
    for name in TURBINE_CASE_NAMES
        @testset "$name" begin
            case = TURBINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = turbine_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = turbine_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = turbine_relative_error(outputs, reference)
                @printf("ELECTRICAL_WIND_TURBINE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = turbine_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_WIND_TURBINE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
