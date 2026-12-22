# 작업 310o: 다상·선형·dq0·단상 PMSM 모델 F1~F6, D1, S1을 기준해와 Simscape 기록에 비교한다.
module ElectricalPMSMMultiphaseBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("pmsm_multiphase_fixtures.jl")
using .ElectricalPMSMMultiphaseFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 4.4e-9 (F2 BDF)의 약 2.3배. 기준해는 문서 변환 행렬을 따로 만든 식의
# DOPRI5 rtol 1e-12다 (fixture 주석).
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_pmsm_multiphase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310o Electrical 다상·선형·dq0·단상 PMSM F1~F6, D1, S1" begin
    for name in PMSM_MULTIPHASE_CASE_NAMES
        @testset "$name" begin
            case = PMSM_MULTIPHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = pmsm_multiphase_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = pmsm_multiphase_case_system(name)
            # 회로망 출력의 앞 행이 기준해 출력과 같은 순서다 (전류 센서, 속도). 각·위치는 비교하지 않는다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = pmsm_multiphase_relative_error(outputs, reference)
                @printf("ELECTRICAL_PMSM_MULTIPHASE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = pmsm_multiphase_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_PMSM_MULTIPHASE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
