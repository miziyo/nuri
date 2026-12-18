# 작업 501c, 501d Fluids Pipe (IL) 시험 모델 P1, P2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILPipesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_pipes_fixtures.jl")
using .ILPipesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 측정 최대 (P1 7.5e-10, P2 1.6e-9)의 4배를 올림했다.
const IL_PIPES_SIMSCAPE_LIMIT = 7e-9

@testset "501c. Fluids 관 (IL) P1, P2" begin
    for name in IL_PIPES_MODELS
        system = build_il_pipes_system(name)
        reference = il_pipes_reference(name)
        simscape = il_pipes_simscape(name)
        if isnothing(simscape)
            println("IL_PIPES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(IL_PIPES_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_PIPES_END_S, n_steps=IL_PIPES_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_pipes_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = il_pipes_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= IL_PIPES_SIMSCAPE_LIMIT
                end
                @printf("IL_PIPES %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol, reference_error,
                    simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
