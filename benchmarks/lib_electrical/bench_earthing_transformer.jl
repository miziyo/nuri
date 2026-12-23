# 작업 311r: Earthing Transformer E1·E2를 기준해에 비교하고, 기준해의 단자 어드미턴스를 Simscape 측정에 비교한다.
module ElectricalEarthingTransformerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("earthing_transformer_fixtures.jl")
using .ElectricalEarthingTransformerFixtures

# 선형 회로망이고 사건이 없다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 3.6e-8, BDF 6.7e-8이다.
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-7, "BDF" => 2e-7)
# Simscape (R2026a) 단자 어드미턴스 (PC linmod, 60·600 Hz)와 기준해 행렬의 차이는 2.1e-13 이하다.
const SIMSCAPE_LIMIT = 1e-10

function simscape_admittance()
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_earthing_transformer_admittance.csv")
    records = Dict{Tuple{String, Float64}, Matrix{ComplexF64}}()
    for line in readlines(path)[2:end]
        fields = split(line, ',')
        key = (String(fields[1]), parse(Float64, fields[2]))
        matrix = get!(records, key, zeros(ComplexF64, 4, 4))
        matrix[parse(Int, fields[3]), parse(Int, fields[4])] = parse(Float64, fields[5]) + im * parse(Float64, fields[6])
    end
    return records
end

@testset "311r Electrical Earthing Transformer" begin
    @testset "Simscape 단자 어드미턴스" begin
        for ((name, frequency_Hz), measured) in simscape_admittance()
            modeled = earthing_admittance(EARTHING_ADMITTANCE_CASES[name], frequency_Hz)
            error = maximum(abs, modeled - measured) / maximum(abs, measured)
            @printf("ELECTRICAL_EARTHING_TRANSFORMER %s %g Hz simscape=%.3e\n", name, frequency_Hz, error)
            @test error <= SIMSCAPE_LIMIT
        end
    end
    for name in EARTHING_CASE_NAMES
        @testset "$name" begin
            case = EARTHING_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = earthing_reference_outputs(name, times_s)
            system = earthing_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c, v_n]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                reference_error = earthing_relative_error(result.outputs["net"], reference)
                @printf("ELECTRICAL_EARTHING_TRANSFORMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
            end
        end
    end
end

end
