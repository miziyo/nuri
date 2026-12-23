# 작업 311x: Average-Value Voltage Source Converter (Three-Phase) V1·V2를 기준해와 Simscape 기록
# (PC, lib_electrical_311x_probe.m)에 비교한다.
module ElectricalAverageValueVSCBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("average_value_vsc_fixtures.jl")
using .ElectricalAverageValueVSCFixtures

# 기준해 (중성점 누설 0) 대 Simscape (누설 1e-6 S): 관측 최대 2.7e-6.
const SIMSCAPE_LIMIT = 1e-5
# Nuri (BDF, 누설 기본 1e-5 S) 대 기준해: 관측 최대 2.7e-5 (누설로 Σ i_k ≠ 0인 만큼).
const REFERENCE_LIMIT = 1e-4

@testset "311x Electrical Average-Value Voltage Source Converter (Three-Phase)" begin
    for name in AVERAGE_VSC_CASE_NAMES
        @testset "$name" begin
            path = joinpath(@__DIR__, "..", "data",
                "simscape_lib_electrical_average_value_converter_three_phase_$(AVERAGE_VSC_CSV_NAMES[name]).csv")
            data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
            # CSV 열: t, V_dc, I_dc, v_a, v_b, v_c, i_a, i_b, i_c, p_ac.
            simscape_error = average_vsc_relative_error(average_vsc_reference(name, data[1, :]), data[2:9, :])
            @printf("ELECTRICAL_AVERAGE_VSC %s simscape=%.3e\n", name, simscape_error)
            @test simscape_error <= SIMSCAPE_LIMIT
            case = AVERAGE_VSC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            result = simulate(average_vsc_case_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = average_vsc_relative_error(result.outputs["net"], average_vsc_reference(name, times_s))
            @printf("ELECTRICAL_AVERAGE_VSC %s BDF reference=%.3e\n", name, error)
            @test error <= REFERENCE_LIMIT
        end
    end
end

end
