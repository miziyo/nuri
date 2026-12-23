# 작업 311s: Zigzag-Delta-Wye Transformer Z1~Z3을 기준해에 비교하고, 기준해의 단자 어드미턴스를 Simscape 측정에 비교한다.
module ElectricalZigzagTransformerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("zigzag_transformer_fixtures.jl")
using .ElectricalZigzagTransformerFixtures

# 선형 회로망이고 사건이 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 2.2e-8, BDF 3.0e-8이다.
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-7, "BDF" => 1e-7)
# Simscape (R2026a) 단자 어드미턴스 (PC linmod, 10가지 설정, 60·600 Hz)와 기준해 행렬의 차이는 3e-12 이하다.
# Simscape는 누설과 R_m을 함께 켜면 수치로 멈춰 그 조합은 측정이 없다 (시간 사례 Z1·Z3은 기준해로만 확인).
const SIMSCAPE_LIMIT = 1e-10

function simscape_admittance()
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_zigzag_transformer_admittance.csv")
    records = Dict{Tuple{String, Float64}, Dict{Tuple{Int, Int}, ComplexF64}}()
    for line in readlines(path)[2:end]
        fields = split(line, ',')
        entries = get!(records, (String(fields[1]), parse(Float64, fields[2])), Dict{Tuple{Int, Int}, ComplexF64}())
        entries[(parse(Int, fields[3]), parse(Int, fields[4]))] = parse(Float64, fields[5]) + im * parse(Float64, fields[6])
    end
    return Dict(key => [entries[(row, column)] for row in 1:maximum(first, keys(entries)),
        column in 1:maximum(last, keys(entries))] for (key, entries) in records)
end

@testset "311s Electrical Zigzag-Delta-Wye Transformer" begin
    @testset "Simscape 단자 어드미턴스" begin
        for ((name, frequency_Hz), measured) in simscape_admittance()
            modeled = zigzag_admittance(ZIGZAG_ADMITTANCE_CASES[name], frequency_Hz)
            error = maximum(abs, modeled - measured) / maximum(abs, measured)
            @printf("ELECTRICAL_ZIGZAG_TRANSFORMER %s %g Hz simscape=%.3e\n", name, frequency_Hz, error)
            @test error <= SIMSCAPE_LIMIT
        end
    end
    for name in ZIGZAG_CASE_NAMES
        @testset "$name" begin
            case = ZIGZAG_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = zigzag_reference_outputs(name, times_s)
            system = zigzag_case_system(name)
            # 회로망 출력은 [i_a1, i_b1, i_c1, (v_a2, v_b2, v_c2), (v_a3, v_b3, v_c3)]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                reference_error = zigzag_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_ZIGZAG_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
            end
        end
    end
end

end
