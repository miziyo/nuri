# 작업 502g 실린더 쿠션 (IL) 시험 모델 K1을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module CylinderCushionBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("cylinder_cushion_fixtures.jl")
using .CylinderCushionFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 독립 기준해 (DOPRI5 rtol 1e-12, 공급 마디는 이분법)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. BDF, NDF는 행정 끝의 꺾인 힘과 플런저 틈의 빠른 면적 변화 때문에 천천히 준다.
const CYLINDER_CUSHION_REFERENCE_LIMITS = (
    K1=((2e-6, 2e-8, 2e-10), (2e-4, 2e-6, 6e-9), (2e-5, 3e-6, 2e-8)),
    K2=((4e-6, 2e-8, 4e-10), (3e-5, 2e-6, 8e-9), (4e-5, 2e-6, 2e-8)))
# Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과 비교하는 한계 (rtol 1e-10). 측정 최대 9.3e-9의 4배를 올림했다.
# K2 (IL-PB)는 Simscape 모델을 따로 만들지 않았다: PC가 강제 기록으로 같은 식 (1.2e-13)임을 확인했다.
const CYLINDER_CUSHION_SIMSCAPE_LIMITS = (K1=4e-8,)

@testset "502g. 실린더 쿠션 (IL, IL-PB) K1, K2" begin
    for name in CYLINDER_CUSHION_MODELS
        system = build_cylinder_cushion_system(name)
        reference = cylinder_cushion_reference(name)
        simscape = cylinder_cushion_simscape(name)
        if isnothing(simscape)
            println("CYLINDER_CUSHION $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(CYLINDER_CUSHION_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=CYLINDER_CUSHION_END_S, n_steps=CYLINDER_CUSHION_STEPS)
                outputs = result.outputs["net"]
                reference_error = cylinder_cushion_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = cylinder_cushion_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(CYLINDER_CUSHION_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("CYLINDER_CUSHION %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
