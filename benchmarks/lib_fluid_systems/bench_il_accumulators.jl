# 작업 504 축압기·탱크 (IL) 시험 모델 A1, T1을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILAccumulatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_accumulators_fixtures.jl")
using .ILAccumulatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록 (R2026a, PC 2026-12-22)과 비교하는 한계 (rtol 1e-10). 측정 최대 (A1 DOPRI5 8.0e-8)의 4배를 올림했다.
const IL_ACCUMULATORS_SIMSCAPE_LIMIT = 4e-7

@testset "504. 축압기·탱크 (IL) A1, T1" begin
    for name in IL_ACCUMULATORS_MODELS
        system = build_il_accumulators_system(name)
        reference = il_accumulators_reference(name)
        simscape = il_accumulators_simscape(name)
        if isnothing(simscape)
            println("IL_ACCUMULATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(IL_ACCUMULATORS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_ACCUMULATORS_END_S, n_steps=IL_ACCUMULATORS_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_accumulators_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = il_accumulators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= IL_ACCUMULATORS_SIMSCAPE_LIMIT
                end
                @printf("IL_ACCUMULATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
