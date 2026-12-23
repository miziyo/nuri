# 작업 311f: Converter (Three-Phase), Rectifier (Three-Phase) 모델 R1, V2, V1을 기준해와 Simscape 기록에 비교한다.
module ElectricalThreePhaseConvertersBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("three_phase_converters_fixtures.jl")
using .ElectricalThreePhaseConverterFixtures

# 정류기 (R1, V2)는 꺼진 다이오드 누설 (1e-5 S)과 원천 L이 매우 빠른 고유값 (−5e7 1/s)을 만들어 DOPRI5가 180초 넘게
# 걸린다. 그래서 정류기는 BDF만, 인버터 V1은 둘 다 돈다. DOPRI5 최대 걸음은 0.1 ms (311d와 같은 까닭).
const DOPRI = ("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12, maximum_step_s=1e-4))
const STIFF = ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12))
const METHODS = Dict("R1" => (STIFF,), "V2" => (STIFF,), "V1" => (DOPRI, STIFF))
# 기준해 한계: 관측한 최대 오차는 R1 1.6e-6, V2 1.6e-6 (BDF; DOPRI5도 같은 값), V1 DOPRI5 9.3e-12, BDF 5.9e-10이고
# 한계는 그 약 2배다. 정류기 오차는 두 풀이기가 같다: 다이오드 전환 시각의 사건 위치 허용차 (약 3e-10 s)에서 온다
# (전환 때 di/dt ≈ 5e5 A/s). 기준해는 따로 쓴 연결표의 구간 아핀 식 + 다이오드 사건 이분법이다 (fixture 주석).
const REFERENCE_LIMITS = Dict(("R1", "BDF") => 3.2e-6, ("V2", "BDF") => 3.2e-6, ("V1", "DOPRI5") => 2e-11,
    ("V1", "BDF") => 1.2e-9)
# Simscape 기록 (R2026a, PC, benchmarks/matlab/lib_electrical_converters_simscape.m): Simscape 관측 최대 1.9e-6 (R1, V2; 기준해와 같은 다이오드 사건 위치 오차), 한계는 그 약 2배다.
const SIMSCAPE_LIMIT = 4e-6

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_three_phase_converters_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311f Electrical Converter (Three-Phase), Rectifier (Three-Phase) R1, V2, V1" begin
    for name in BRIDGE_CASE_NAMES
        @testset "$name" begin
            case = BRIDGE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = bridge_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = bridge_case_system(name)
            for (label, make_method) in METHODS[name]
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = bridge_relative_error(name, outputs, reference)
                @printf("ELECTRICAL_THREE_PHASE_CONVERTERS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[(name, label)]
                if simscape !== nothing
                    simscape_error = bridge_relative_error(name, outputs, simscape)
                    @printf("ELECTRICAL_THREE_PHASE_CONVERTERS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
