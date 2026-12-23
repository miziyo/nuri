# 작업 311x: H-Bridge B1~B4를 기준해와 Simscape 기록 (PC, lib_electrical_311x_probe.m)에 비교한다.
module ElectricalHBridgeBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("h_bridge_fixtures.jl")
using .ElectricalHBridgeFixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 대 Simscape (R2026a): 관측 최대 1.0e-7.
const SIMSCAPE_LIMIT = 1e-6
# Nuri 대 기준해: 관측 최대 1.7e-6 (PWM 펄스 경사 1 ns 때문에 스위칭 시각이 0.5 ns 늦음).
const REFERENCE_LIMIT = 5e-6

@testset "311x Electrical H-Bridge" begin
    for name in H_BRIDGE_CASE_NAMES
        @testset "$name" begin
            path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_h_bridge_$(H_BRIDGE_CSV_NAMES[name]).csv")
            data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
            simscape_error = h_bridge_relative_error(h_bridge_reference(name, data[1, :]), data[2:3, :])
            @printf("ELECTRICAL_H_BRIDGE %s simscape=%.3e\n", name, simscape_error)
            @test simscape_error <= SIMSCAPE_LIMIT
            case = H_BRIDGE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            # 스위칭 시각 (5 µs의 배수)과 겹치지 않는 홀수 기록 점만 비교한다.
            reference = h_bridge_reference(name, times_s)[:, 2:2:end]
            for (label, make_method) in METHODS
                result = simulate(h_bridge_case_system(name), make_method(); t_end=case.stop_s, n_steps=case.steps)
                error = h_bridge_relative_error(result.outputs["net"][:, 2:2:end], reference)
                @printf("ELECTRICAL_H_BRIDGE %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
            end
        end
    end
end

end
