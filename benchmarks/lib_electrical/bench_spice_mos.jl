# 작업 310r: SPICE NMOS·PMOS 모델 M1~M4, P1~P2를 기준해와 Simscape 기록에 비교한다.
module ElectricalSpiceMOSBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("spice_mos_fixtures.jl")
using .ElectricalSpiceMOSFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-14에서 관측한 최대 오차의 약 2배. 정적 경우 (M1, M2, P1)는 4e-16, 전하 경우는
# 1.1e-9 (P2 BDF)다. M4 DOPRI5만 1.0e-7 (벌크 전류 행, t ≈ 1.5 ms)이다: Level 3 식은 영역 경계 (약반전, V_dsat,
# 속도 포화)에서 미분이 끊겨 DOPRI5가 그 근처에서 큰 오차를 남긴다 (같은 경우 BDF는 2.4e-9). 기준해는 따로 쓴 문서 식과
# 회로 식, 전하 경우는 DOPRI5 rtol 1e-12다 (fixture 주석).
const REFERENCE_LIMIT = 2.5e-9
const LEVEL3_DOPRI_LIMIT = 1.5e-7
# Simscape 한계는 1e-5다. 벌크 전류 행은 분모 하한 1e-10 A를 쓴다 (기록 잡음, docs/problems/171).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_spice_mos_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310r Electrical SPICE NMOS·PMOS M1~M4, P1~P2" begin
    for name in SPICE_MOS_CASE_NAMES
        @testset "$name" begin
            case = SPICE_MOS_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = spice_mos_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = spice_mos_case_system(name)
            # 회로망 출력은 [드레인 전류, 게이트 전류, 벌크 전류] (전류 센서 세 개)다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-14)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = spice_mos_relative_error(outputs, reference)
                @printf("ELECTRICAL_SPICE_MOS %s %s reference=%.3e\n", name, label, reference_error)
                limit = name == "M4" && label == "DOPRI5" ? LEVEL3_DOPRI_LIMIT : REFERENCE_LIMIT
                @test reference_error <= limit
                if simscape !== nothing
                    simscape_error = spice_mos_relative_error(outputs, simscape; bulk_floor_A=1e-10)
                    @printf("ELECTRICAL_SPICE_MOS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
