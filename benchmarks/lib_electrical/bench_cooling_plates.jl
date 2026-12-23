# 작업 320e: 냉각판 모델 Q1~Q3을 손수 지은 기준 망과 Simscape 기록에 비교한다.
module ElectricalCoolingPlatesBenchmark

using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("cooling_plates_fixtures.jl")
using .ElectricalCoolingPlatesFixtures

# 작은 열액체 관 (부피 ~4e-7 m³)의 압력 동특성이 강성이라 DOPRI5는 t = 0에서 걸음이 너무 작아진다 → BDF만.
# 기준 망 한계: 같은 식을 부품 순서만 달리 지은 망이다. 관측 최대 8.6e-11 (Q3)의 약 10배.
const REFERENCE_LIMIT = 1e-9
# Simscape 한계: 관 식은 059b Pipe (TL)와 같다. Simscape 냉각판의 관은 동적 압축성을 끈다. 공통 PipeTL은 압축성을 끌 수
# 없어 관 압력이 모두 처음 압력에서 시작하므로 t = 0의 dP만 다르다 (docs/problems/172 2번, 0.5 s에는 이미 같다).
# 그래서 Simscape 비교는 t = 0 기록을 뺀다. 관측 Q1 6.1e-6, Q2 1.7e-4, Q3 1.6e-4.
const SIMSCAPE_LIMIT = 1e-3

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_cooling_plates_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "320e Cooling Plates Q1~Q3" begin
    for name in COOLING_CASE_NAMES
        @testset "$name" begin
            case = COOLING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            simscape = simscape_outputs(name, times_s)
            method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
            outputs = simulate(cooling_case_system(name), method; t_end=case.stop_s, n_steps=case.steps).outputs["net"]
            reference = simulate(cooling_reference_system(name), method; t_end=case.stop_s,
                n_steps=case.steps).outputs["net"]
            reference_error = cooling_relative_error(outputs, reference)
            @printf("COOLING_PLATES %s BDF reference=%.3e\n", name, reference_error)
            @test reference_error <= REFERENCE_LIMIT
            if simscape !== nothing
                simscape_error = cooling_relative_error(outputs[1:size(simscape, 1), 2:end], simscape[:, 2:end])
                @printf("COOLING_PLATES %s BDF simscape=%.3e\n", name, simscape_error)
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
end

end
