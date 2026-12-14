# 등온 액체 기계 변환기 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module ILConvertersBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_converters_fixtures.jl")
using .ILConvertersFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "058c. 등온 액체 기계 변환기 C1, C2, C3" begin
    for name in IL_CONVERTERS_MODELS
        system = build_il_converters_system(name)
        # B1은 액체 압력과 운동 방정식의 ode89 독립 기준해 (il_converters_reference.m, RelTol 1e-13), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-13).
        reference = il_converters_reference(name)
        simscape = il_converters_reference(name; simscape=true)
        reference_limits = getproperty(IL_CONVERTERS_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(IL_CONVERTERS_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_CONVERTERS_END_S, n_steps=IL_CONVERTERS_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_converters_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = il_converters_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("IL_CONVERTERS %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
