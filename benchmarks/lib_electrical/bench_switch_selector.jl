# 작업 311l: Semiconductor Switch Selector (Switch) 모델 S1~S6을 기준해와 Simscape 기록에 비교한다.
module ElectricalSwitchSelectorBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("switch_selector_fixtures.jl")
using .ElectricalSwitchSelectorFixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 이상 소자 (S1~S5)는 구간마다 상수인 닫힌 식, S6은 같은 회로를 직접 만든 결과라 반올림 크기만 남는다.
const REFERENCE_LIMIT = 1e-12
const SIMSCAPE_LIMIT = 1e-4

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_switch_selector_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311l Electrical Semiconductor Switch Selector S1-S6" begin
    for name in SWITCH_SELECTOR_CASE_NAMES
        @testset "$name" begin
            case = SWITCH_SELECTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            simscape = simscape_outputs(name, times_s)
            # 회로망 출력은 [원천 전류]이다.
            for (label, make_method) in METHODS
                if name == "S6" && label == "DOPRI5"
                    continue
                end
                run(system) = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps).outputs["net"]
                reference = switch_selector_reference_outputs(name, times_s; simulate_direct=run)
                outputs = run(switch_selector_case_system(name))
                reference_error = switch_selector_relative_error(outputs, reference)
                @printf("ELECTRICAL_SWITCH_SELECTOR %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = switch_selector_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SWITCH_SELECTOR %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
