# 작업 311x: 3상 변압기 (2권선·3권선) 포화를 기준해와 Simscape 무부하 기록 (PC, lib_electrical_311x_probe.m)에 비교한다.
module ElectricalTransformerSaturationBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("transformer_saturation_fixtures.jl")
using .ElectricalTransformerSaturationFixtures

# 기준해 대 Simscape (R2026a, rtol 1e-9): 관측 최대 3.1e-6 (S1 2차 선간 전압).
const SIMSCAPE_LIMIT = 1e-5
# Nuri BDF 대 기준해: 관측 최대 4.1e-6 (S1, 포화 꺾임을 지나는 돌입 전류).
const REFERENCE_LIMIT = 1e-5

function simscape_record(name)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_$(SATURATION_CSV_NAMES[name]).csv")
    return reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
end

@testset "311x Electrical Transformer Saturation (Three-Phase)" begin
    for name in SATURATION_CASE_NAMES
        @testset "$name" begin
            data = simscape_record(name)
            reference = saturation_reference(name, data[1, :])
            # CSV 열: t, i_a1, i_b1, i_c1, v_ab2, v_bc2.
            mine = vcat(reference[1:3, :], (reference[4, :] .- reference[5, :])', (reference[5, :] .- reference[6, :])')
            simscape_error = saturation_relative_error(mine, data[2:6, :])
            @printf("ELECTRICAL_TRANSFORMER_SATURATION %s simscape=%.3e\n", name, simscape_error)
            @test simscape_error <= SIMSCAPE_LIMIT
            case = SATURATION_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = saturation_reference(name, times_s)[1:6, :]
            result = simulate(saturation_case_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = saturation_relative_error(result.outputs["net"], reference)
            @printf("ELECTRICAL_TRANSFORMER_SATURATION %s BDF reference=%.3e\n", name, error)
            @test error <= REFERENCE_LIMIT
        end
    end
end

end
