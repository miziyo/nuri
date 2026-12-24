# 작업 202: Driveline 연결 블록 모델 C1~C5를 기준해와 Simscape 기록에 비교한다.
module DrivelineCouplingsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("couplings_fixtures.jl")
using .DrivelineCouplingsFixtures: CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 100
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 4.5e-8 (C3 DOPRI5)의 약 7배.
const REFERENCE_LIMIT = 3e-7
# Simscape 한계: 유연성 매개변수를 같게 둔 모델에서 두 풀이기 오차만 남는다.
const SIMSCAPE_LIMIT = 1e-5

# C7은 Simscape Transmission의 기어 각 안정화 강성 kp를 1e9로 키운 기록과 비교한다 (Nuri는 이상 구속).
# 기본값 (kp 3e5, kv 3e4) 기록 simscape_lib_driveline_couplings_C7.csv와는 3.2e-5 다르다 (docs/reports/219b).
const SIMSCAPE_RECORD_NAMES = Dict("C7" => "C7_stiff")

# simscape_lib_driveline_couplings.m이 PC에서 쓴 기록 (열: t, 출력들). 없으면 nothing.
function simscape_outputs(name, times_s)
    record_name = get(SIMSCAPE_RECORD_NAMES, name, name)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_couplings_$(record_name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "202 Driveline 연결 C1~C5" begin
    for name in CASE_NAMES
        @testset "$name" begin
            stop_s = CASES[name].stop_s
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs["net"]
                reference_error = relative_error(outputs, reference)
                @printf("DRIVELINE_COUPLINGS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = relative_error(outputs, simscape)
                    @printf("DRIVELINE_COUPLINGS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
