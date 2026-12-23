# 작업 311v·311w: Nonlinear Transformer (2권선·3권선)를 기준해와 Simscape 측정 (단자 어드미턴스, 무부하 시간 기록)에 비교한다.
module ElectricalNonlinearTransformerBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("nonlinear_transformer_fixtures.jl")
using .ElectricalNonlinearTransformerFixtures

# 열린 권선의 누설 인덕터와 기생 컨덕턴스는 시간 상수 L·G ≈ 1e-13 s라서 BDF만 쓴다.
# 기준해 한계: 관측한 최대 오차는 8.6e-8이다.
const REFERENCE_LIMIT = 5e-7
# Simscape (R2026a) 단자 어드미턴스 (PC linmod, 결합·분리·3권선, 60·600 Hz)와의 차이는 2.5e-15 이하다.
const ADMITTANCE_LIMIT = 1e-12
# Simscape 무부하 기록 (ode23t, rtol 1e-9, 기록 시각은 풀이기 점)과 기준해의 차이: 관측 최대 2.1e-5 (표 방식의 2차 전압).
# 311w Smooth 7.0e-6, 히스테리시스 5.0e-7.
const NO_LOAD_LIMIT = 1e-4
const NO_LOAD_CASES = ("linear", "saturation_point", "flux_current", "bh", "initial_current", "initial_flux", "three_winding",
    "flux_current_smooth", "bh_smooth", "hysteresis", "hysteresis_minor", "hysteresis_other")

data_path(name) = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_nonlinear_transformer_$(name).csv")
csv_rows(name) = [split(line, ',') for line in readlines(data_path(name))[2:end]]

@testset "311v·311w Electrical Nonlinear Transformer" begin
    @testset "Simscape 단자 어드미턴스" begin
        rows = csv_rows("admittance")
        for kind in unique(String(row[1]) for row in rows), frequency_Hz in unique(parse(Float64, row[2]) for row in rows)
            selected = [row for row in rows if row[1] == kind && parse(Float64, row[2]) == frequency_Hz]
            size_n = maximum(parse(Int, row[3]) for row in selected)
            measured = zeros(ComplexF64, size_n, size_n)
            for row in selected
                measured[parse(Int, row[3]), parse(Int, row[4])] = parse(Float64, row[5]) + im * parse(Float64, row[6])
            end
            error = maximum(abs, nonlinear_transformer_admittance(kind, frequency_Hz) - measured) / maximum(abs, measured)
            @printf("ELECTRICAL_NONLINEAR_TRANSFORMER %s %g Hz admittance=%.3e\n", kind, frequency_Hz, error)
            @test error <= ADMITTANCE_LIMIT
        end
    end
    @testset "Simscape 무부하 기록" begin
        rows = csv_rows("no_load")
        for name in NO_LOAD_CASES
            selected = [row for row in rows if row[1] == name]
            times_s = [parse(Float64, row[2]) for row in selected]
            # CSV 열: 1차 전류, 2차 전압, 자화 전류, 자속.
            measured = reduce(hcat, [[parse(Float64, row[k]) for k in 4:7] for row in selected])
            reference = nonlinear_transformer_reference(name, times_s)
            reference = reference[[1, 2, end - 1, end], :]
            error = nonlinear_transformer_relative_error(reference, measured)
            @printf("ELECTRICAL_NONLINEAR_TRANSFORMER %s simscape=%.3e\n", name, error)
            @test error <= NO_LOAD_LIMIT
        end
    end
    for name in NONLINEAR_TRANSFORMER_CASE_NAMES
        @testset "$name" begin
            case = NONLINEAR_TRANSFORMER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = nonlinear_transformer_reference(name, times_s)[1:(end - 2), :]
            result = simulate(nonlinear_transformer_case_system(name), BDF(; relative_tolerance=1e-10,
                absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
            error = nonlinear_transformer_relative_error(result.outputs["net"], reference)
            @printf("ELECTRICAL_NONLINEAR_TRANSFORMER %s BDF reference=%.3e\n", name, error)
            @test error <= REFERENCE_LIMIT
        end
    end
end

end
