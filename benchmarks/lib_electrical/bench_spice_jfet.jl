# 작업 310q: SPICE NJFET·PJFET 모델 J1~J3, P1~P2를 기준해와 Simscape 기록에 비교한다.
module ElectricalSpiceJFETBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("spice_jfet_fixtures.jl")
using .ElectricalSpiceJFETFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-14에서 관측한 최대 오차 7.9e-10 (J1, P1: 게이트 전류가 GMIN 크기 1e-11 A라
# 상대 오차가 커 보인다)의 약 2배. 기준해는 따로 쓴 문서 식과 회로 식의 Newton 풀이, 전하 경우는 DOPRI5 rtol 1e-12다.
const REFERENCE_LIMIT = 2e-9
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_spice_jfet_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310q Electrical SPICE NJFET·PJFET J1~J3, P1~P2" begin
    for name in SPICE_JFET_CASE_NAMES
        @testset "$name" begin
            case = SPICE_JFET_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = spice_jfet_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = spice_jfet_case_system(name)
            # 회로망 출력은 [드레인 전류, 게이트 전류] (전류 센서 두 개)다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-14)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = spice_jfet_relative_error(outputs, reference)
                @printf("ELECTRICAL_SPICE_JFET %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = spice_jfet_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SPICE_JFET %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
