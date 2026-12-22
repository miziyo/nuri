# 작업 311a: Piezo Bender 모델 B1, B2를 기준해와 Simscape 기록에 비교한다.
module ElectricalPiezoBenderBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("piezo_bender_fixtures.jl")
using .ElectricalPiezoBenderFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차는 DOPRI5 1.9e-10 (B2 전류), BDF 1.6e-8 (B1 속도)이고 한계는
# 그 약 2배다. 기준해는 따로 조립한 행렬의 축소 계를 행렬 지수로 푼 것이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 4e-10, "BDF" => 3.2e-8)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_piezo_bender_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311a Electrical Piezo Bender B1, B2" begin
    for name in BENDER_CASE_NAMES
        @testset "$name" begin
            case = BENDER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = bender_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = bender_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = bender_relative_error(outputs, reference)
                @printf("ELECTRICAL_PIEZO_BENDER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = bender_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_PIEZO_BENDER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
