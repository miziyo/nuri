# 작업 311u: Phase-Shifting Transformer P12~P48을 기준해에 비교하고, 기준해의 단자 어드미턴스를 Simscape 측정에 비교한다.
module ElectricalPhaseShiftingTransformerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("phase_shifting_transformer_fixtures.jl")
using .ElectricalPhaseShiftingTransformerFixtures

# 선형 회로망이고 사건이 없다. 누설이 작은 단권 변압기라 강성이 크다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 6.0e-7 (P48, 강성에서 걸음 오차가 쌓임), BDF 1.3e-8이다.
const REFERENCE_LIMITS = Dict("DOPRI5" => 2e-6, "BDF" => 1e-7)
# Simscape (R2026a) 단자 어드미턴스 (PC linmod, 60·600 Hz)와 기준해 행렬의 차이: 12·18·24펄스 6.4e-11 이하,
# 48펄스 7.5e-6 (24·48펄스는 모든 단자를 전압원에 바로 이으면 Simscape 선형화가 발산해서 24펄스는 일부 포트만,
# 48펄스는 직렬 인덕터를 거쳐 쟀다. 48펄스 측정 행렬 자체의 비대칭이 5e-6이다).
const SIMSCAPE_LIMITS = Dict(12 => 1e-10, 18 => 1e-10, 24 => 1e-9, 48 => 2e-5)
# 측정 사례: (펄스 수, 이은 포트).
const MEASURED = Dict("12pulse" => (12, 1:3), "18pulse" => (18, 1:4), "24pulse_secondary1" => (24, [1, 2]),
    "24pulse_secondary2" => (24, [1, 3]), "24pulse_secondary3" => (24, [1, 4]), "24pulse_secondary4" => (24, [1, 5]),
    "24pulse_secondary1_4" => (24, [1, 2, 5]), "48pulse" => (48, 1:9))

function simscape_admittance()
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_phase_shifting_transformer_admittance.csv")
    records = Dict{Tuple{String, Float64}, Dict{Tuple{Int, Int}, ComplexF64}}()
    for line in readlines(path)[2:end]
        fields = split(line, ',')
        entries = get!(records, (String(fields[1]), parse(Float64, fields[2])), Dict{Tuple{Int, Int}, ComplexF64}())
        entries[(parse(Int, fields[3]), parse(Int, fields[4]))] = parse(Float64, fields[5]) + im * parse(Float64, fields[6])
    end
    return Dict(key => [entries[(row, column)] for row in 1:maximum(first, keys(entries)),
        column in 1:maximum(last, keys(entries))] for (key, entries) in records)
end

@testset "311u Electrical Phase-Shifting Transformer" begin
    @testset "Simscape 단자 어드미턴스" begin
        for ((name, frequency_Hz), measured) in simscape_admittance()
            pulses, ports = MEASURED[name]
            modeled = phase_shifting_admittance(pulses, frequency_Hz, ports)
            error = maximum(abs, modeled - measured) / maximum(abs, measured)
            @printf("ELECTRICAL_PHASE_SHIFTING_TRANSFORMER %s %g Hz simscape=%.3e\n", name, frequency_Hz, error)
            @test error <= SIMSCAPE_LIMITS[pulses]
        end
    end
    for name in PHASE_SHIFTING_CASE_NAMES
        @testset "$name" begin
            case = PHASE_SHIFTING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = phase_shifting_reference_outputs(name, times_s)
            system = phase_shifting_case_system(name)
            # 회로망 출력은 [i_a1, i_b1, i_c1, 2차 포트 차례로 v_a, v_b, v_c]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                reference_error = phase_shifting_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_PHASE_SHIFTING_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
            end
        end
    end
end

end
