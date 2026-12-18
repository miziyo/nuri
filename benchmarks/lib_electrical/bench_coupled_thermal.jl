# 작업 306a: 결합 인덕터와 열 모델 H1~H7을 기준해와 Simscape 기록에 비교한다.
module ElectricalCoupledThermalBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("coupled_thermal_fixtures.jl")
using .ElectricalCoupledThermalFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 관측한 최대 오차 1.6e-9 (H3 BDF)의 약 6배. 열 모델 (H3~H7)은 절대 온도 300 K가 허용 오차를
# 차지해서 rtol 1e-12로 푼다 (1e-10이면 오차가 온도 상승의 1e-7까지 커진다). 전기 모델은 rtol 1e-10이다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_coupled_thermal_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "306a Electrical 결합 인덕터·열 모델 H1~H7" begin
    for name in COUPLED_THERMAL_CASE_NAMES
        @testset "$name" begin
            case = COUPLED_THERMAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = coupled_thermal_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = coupled_thermal_case_system(name)
            for (label, method_type) in METHODS
                tolerance = name in ("H1", "H2") ? 1e-10 : 1e-12
                method = method_type(; relative_tolerance=tolerance, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = coupled_thermal_relative_error(name, outputs, reference)
                @printf("ELECTRICAL_COUPLED_THERMAL %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = coupled_thermal_relative_error(name, outputs, simscape)
                    @printf("ELECTRICAL_COUPLED_THERMAL %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
