# 작업 502h 실린더 쿠션 (TL) 시험 모델 K3를 같은 회로 기준해와 (있으면) Simscape 기록으로 검증한다.
module CylinderCushionTLBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("cylinder_cushion_tl_fixtures.jl")
using .CylinderCushionTLFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 같은 회로 기준해 (BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const CYLINDER_CUSHION_TL_REFERENCE_LIMITS = (K3=((7e-5, 1e-6, 1e-8), (8e-6, 2e-7, 5e-9), (2e-5, 3e-7, 4e-9)),)
# Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과 비교하는 한계 (rtol 1e-10). 측정 최대 2.7e-9의 4배를 올림했다.
const CYLINDER_CUSHION_TL_SIMSCAPE_LIMITS = (K3=2e-8,)

@testset "502h. 실린더 쿠션 (TL) K3" begin
    for name in CYLINDER_CUSHION_TL_MODELS
        system = build_cylinder_cushion_tl_system(name)
        reference = cylinder_cushion_tl_reference(name)
        simscape = cylinder_cushion_tl_simscape(name)
        if isnothing(simscape)
            println("CYLINDER_CUSHION_TL $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(CYLINDER_CUSHION_TL_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=CYLINDER_CUSHION_TL_END_S, n_steps=CYLINDER_CUSHION_TL_STEPS)
                outputs = result.outputs["net"]
                reference_error = cylinder_cushion_tl_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = cylinder_cushion_tl_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(CYLINDER_CUSHION_TL_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("CYLINDER_CUSHION_TL %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
