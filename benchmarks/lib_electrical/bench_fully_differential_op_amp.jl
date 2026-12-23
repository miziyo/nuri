# 작업 312d: Fully Differential Op-Amp를 PC Simscape 기록 (lib_electrical_311y_probe.m G 사례)에 비교한다.
module ElectricalFullyDifferentialBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem: simulate
using Printf
using Test

include("fully_differential_op_amp_fixtures.jl")
using .ElectricalFullyDifferentialFixtures

# 관측 최대: 전압 6.0e-6 (G5, 계단 뒤 첫 기록), 입력 전류 중앙값 (아래 출력 참고).
const VOLTAGE_LIMIT = 3e-5
const CURRENT_LIMIT = 1e-3

fd_method(name) = name in ("G5", "G6") ? DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-14) :
    BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-13)

@testset "312d Electrical Fully Differential Op-Amp" begin
    for name in FD_COMPARED_CASES
        @testset "$name" begin
            path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_311y_$(FD_CSV_NAMES[name]).csv")
            record = fd_simscape_record(path, name)
            times_s = fd_case_times(name)
            result = simulate(fd_case_system(name), fd_method(name); t_end=times_s[end], n_steps=length(times_s) - 1)
            voltage, current = fd_errors(name, result.outputs["net"], record)
            @printf("ELECTRICAL_FULLY_DIFFERENTIAL %s voltage=%.3e current=%.3e\n", name, voltage, current)
            @test voltage <= VOLTAGE_LIMIT
            @test current <= CURRENT_LIMIT
        end
    end
end

end
