# 작업 502e 실린더 마찰 시험 모델 F1 (IL), F2 (TL)을 기준해와 (있으면) Simscape 기록으로 검증한다.
module CylinderFrictionBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("cylinder_friction_fixtures.jl")
using .CylinderFrictionFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (F1 독립 식 DOPRI5 rtol 1e-12, F2 같은 회로 BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF,
# 각 열은 rtol 1e-6, 1e-8, 1e-10. 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const CYLINDER_FRICTION_REFERENCE_LIMITS = (
    F1=((6e-6, 6e-8, 4e-10), (3e-5, 7e-7, 2e-8), (6e-5, 2e-6, 8e-9)),
    F2=((6e-6, 7e-8, 9e-10), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 6e-9)))
# Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과 비교하는 한계 (rtol 1e-10). 측정 최대의 4배를 올림했다.
# 측정: F1 1.2e-8, F2 1.9e-9.
const CYLINDER_FRICTION_SIMSCAPE_LIMITS = (F1=5e-8, F2=8e-9)

@testset "502e. 실린더 마찰 (IL, TL) F1, F2" begin
    for name in CYLINDER_FRICTION_MODELS
        system = build_cylinder_friction_system(name)
        reference = cylinder_friction_reference(name)
        simscape = cylinder_friction_simscape(name)
        if isnothing(simscape)
            println("CYLINDER_FRICTION $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(CYLINDER_FRICTION_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=CYLINDER_FRICTION_END_S, n_steps=CYLINDER_FRICTION_STEPS)
                outputs = cylinder_friction_outputs(name, result.outputs["net"])
                reference_error = cylinder_friction_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = cylinder_friction_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(CYLINDER_FRICTION_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("CYLINDER_FRICTION %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
