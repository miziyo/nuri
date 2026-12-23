# 작업 311y: Synchronous Machine Round Rotor·Salient Pole (G1, G2, P1, P2)와 Model 1.0 (S1, S2)을 기준해에 비교한다.
# 작업 312c: 기준해를 PC Simscape 기록 (A1~B2s, lib_electrical_311y_probe.m)에 비교한다.
module ElectricalSynchronousWoundBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("synchronous_machines_wound_fixtures.jl")
include("synchronous_machine_model1_fixtures.jl")
using .ElectricalSynchronousWoundFixtures
using .ElectricalSynchronousModel1Fixtures

const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# Nuri 대 기준해: 관측 최대 1.8e-7 (무부하 사례의 μA 전류 행), 부하 사례 2.2e-10, Model 1.0 7.4e-9.
const REFERENCE_LIMIT = 1e-6
# 기준해 대 Simscape (R2026a): 관측 최대 4.0e-7 (B2s 토크, 정상 자속 시작 부하 사례).
const SIMSCAPE_LIMIT = 2e-6

@testset "311y Electrical 계자 권선 동기 기계" begin
    for name in sort(collect(keys(SIMSCAPE_WOUND_CSV_NAMES)))
        @testset "Simscape $name" begin
            path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_311y_$(SIMSCAPE_WOUND_CSV_NAMES[name]).csv")
            data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
            # CSV 열: t, v_a, v_b, v_c, i_fd, 토크, i_a, … → 기준해 행 순서 (v_a, i_a, i_fd, 토크).
            error = synchronous_wound_relative_error(synchronous_wound_reference(name, data[1, :]), data[[2, 7, 5, 6], :])
            @printf("ELECTRICAL_SYNCHRONOUS_WOUND %s simscape=%.3e\n", name, error)
            @test error <= SIMSCAPE_LIMIT
        end
    end
    for name in SYNCHRONOUS_WOUND_CASE_NAMES
        @testset "$name" begin
            case = SYNCHRONOUS_WOUND_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = synchronous_wound_reference(name, times_s)
            result = simulate(synchronous_wound_case_system(name), BDF(; relative_tolerance=1e-10,
                absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
            error = synchronous_wound_relative_error(result.outputs["net"], reference)
            @printf("ELECTRICAL_SYNCHRONOUS_WOUND %s BDF reference=%.3e\n", name, error)
            @test error <= REFERENCE_LIMIT
        end
    end
    for name in MODEL1_CASE_NAMES
        @testset "$name" begin
            case = MODEL1_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = model1_reference(name, times_s)
            for (label, make_method) in METHODS
                result = simulate(model1_case_system(name), make_method(); t_end=case.stop_s, n_steps=case.steps)
                error = model1_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_SYNCHRONOUS_MODEL1 %s %s reference=%.3e\n", name, label, error)
                @test error <= REFERENCE_LIMIT
            end
        end
    end
end

end
