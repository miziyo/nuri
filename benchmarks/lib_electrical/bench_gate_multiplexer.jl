# 작업 312o: Gate Multiplexer 5종을 PC Simscape 기록 (docs/problems/312o-pc-probe.md 4절)과 311f 기준해에 비교한다.
# - six_pulse_ps, six_pulse_electrical: Converter (Three-Phase) + 6펄스 멀티플렉서, BDF rtol 1e-9. 바뀌는 순간 ±20 µs는 뺀다
#   (PC 비교와 같음). 판정: 열마다 최대 크기로 나눈 오차 ≤ 1e-5.
# - V1 (311f 인버터)를 PS·Electrical (`reference_ports=:floating`) 멀티플렉서로: 기준해 ≤ 1e-9.
module ElectricalGateMultiplexerBenchmark

using NuriNetwork
using NuriODE: BDF, DormandPrince
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "gate_multiplexer_fixtures.jl"))
using .ElectricalGateMultiplexerFixtures

@testset "312o Electrical Gate Multiplexer" begin
    for gate_control in (:ps, :electrical)
        @testset "six_pulse_$gate_control" begin
            times_s, record = six_pulse_record(gate_control)
            result = simulate(six_pulse_system(gate_control), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            rows = six_pulse_compare_rows(times_s)
            worst = maximum(maximum(abs, values[k, rows] .- record[k, rows]) / maximum(abs, record[k, :])
                            for k in axes(record, 1))
            @printf("ELECTRICAL_GATE_MULTIPLEXER six_pulse_%s simscape=%.3e\n", gate_control, worst)
            @test worst <= 1e-5
        end
        @testset "V1_$gate_control" begin
            times_s = collect(range(0.0, 0.04; length=81))
            reference = bridge_reference_outputs("V1", times_s)
            result = simulate(mux_inverter_system(gate_control), DormandPrince(; relative_tolerance=1e-10,
                absolute_tolerance=1e-12, maximum_step_s=1e-4); t_end=0.04, n_steps=80)
            outputs = result.outputs["net"]
            load_error = maximum(abs, outputs[2, :] .- reference[1, :]) / maximum(abs, reference[1, :])
            @printf("ELECTRICAL_GATE_MULTIPLEXER V1_%s load_current=%.3e\n", gate_control, load_error)
            @test load_error <= 1e-9
            if gate_control === :ps
                @test bridge_relative_error("V1", outputs[1:2, :], reference) <= 1e-9
            end
        end
    end
end

end
