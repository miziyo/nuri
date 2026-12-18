# 작업 310h: Winding 모델 W1~W2를 기준해와 Simscape 기록에 비교한다.
module ElectricalWindingBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("winding_fixtures.jl")
using .ElectricalWindingFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 관측 최대 1.0e-9 (W1 BDF)의 10배. 절대 허용 오차는 경우별 1e-17 (자속 1e-5 Wb 크기)이다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_winding_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310h Electrical Winding W1~W2" begin
    for name in WINDING_CASE_NAMES
        @testset "$name" begin
            case = WINDING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = winding_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = winding_case_system(name)
            # 회로망 출력은 [단자 전류, 핵 자속]이다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=case.absolute_tolerance)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = winding_relative_error(outputs, reference)
                @printf("ELECTRICAL_WINDING %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = winding_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_WINDING %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
