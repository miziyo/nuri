# 작업 503e 원심 펌프 시험 모델 C1 (IL 해석), C2 (IL 1-D 표), C3 (IL 2-D 표), C4 (TL 해석)를
# 기준해와 (있으면) Simscape 기록으로 검증한다.
module CentrifugalPumpBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("centrifugal_pump_fixtures.jl")
using .CentrifugalPumpFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (IL: 독립 식 DOPRI5 rtol 1e-12, TL: 같은 회로 BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF,
# 각 열은 rtol 1e-6, 1e-8, 1e-10. 측정 최대의 4배를 유효숫자 한 자리로 올림했다. C3은 2-D 표의 최소 속도 꺾임을 지나 천천히 준다.
const CENTRIFUGAL_PUMP_REFERENCE_LIMITS = (
    C1=((2e-6, 1e-8, 7e-11), (3e-5, 4e-7, 1e-8), (3e-5, 4e-7, 9e-9)),
    C2=((5e-6, 8e-7, 1e-8), (2e-5, 6e-7, 2e-8), (3e-5, 7e-7, 1e-8)),
    C3=((7e-5, 4e-6, 5e-8), (5e-5, 3e-7, 8e-9), (2e-5, 3e-7, 5e-9)),
    C4=((9e-7, 7e-9, 2e-10), (2e-5, 3e-7, 7e-9), (2e-5, 3e-7, 7e-9)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). PC 측정 (2026-12-23) 최대의 4배를 올림했다.
const CENTRIFUGAL_PUMP_SIMSCAPE_LIMITS = (C1=1e-8, C2=2e-8, C3=5e-8, C4=7e-9)

@testset "503e. 원심 펌프 (IL, TL) C1–C4" begin
    for name in CENTRIFUGAL_PUMP_MODELS
        system = build_centrifugal_pump_system(name)
        reference = centrifugal_pump_reference(name)
        simscape = centrifugal_pump_simscape(name)
        if isnothing(simscape)
            println("CENTRIFUGAL_PUMP $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(CENTRIFUGAL_PUMP_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=CENTRIFUGAL_PUMP_END_S, n_steps=CENTRIFUGAL_PUMP_STEPS)
                outputs = result.outputs["net"]
                reference_error = centrifugal_pump_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = centrifugal_pump_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(CENTRIFUGAL_PUMP_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("CENTRIFUGAL_PUMP %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
