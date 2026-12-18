# 작업 500 등온 액체 이음 F1, F2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILFittingsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_fittings_fixtures.jl")
using .ILFittingsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생긴 뒤 측정값으로 정한다.
const IL_FITTINGS_SIMSCAPE_LIMIT = 1e-6

@testset "500. 등온 액체 이음 F1, F2" begin
    for name in IL_FITTINGS_MODELS
        system = build_il_fittings_system(name)
        # F1은 시각마다 이분법으로 푼 직렬 사슬, F2는 2상태 ODE의 DOPRI5 해 (rtol 1e-12)다.
        reference = il_fittings_reference(name)
        simscape = il_fittings_simscape(name)
        if isnothing(simscape)
            println("IL_FITTINGS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(IL_FITTINGS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_FITTINGS_END_S, n_steps=IL_FITTINGS_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_fittings_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = il_fittings_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= IL_FITTINGS_SIMSCAPE_LIMIT
                end
                @printf("IL_FITTINGS %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
