# 작업 503f 사판 시험 모델 S1, S2와 밸브판 오리피스 (IL) 시험 모델 V1, V2를
# 기준해와 (있으면) Simscape 기록으로 검증한다.
module PumpAuxiliaryBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pump_auxiliary_fixtures.jl")
using .PumpAuxiliaryFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (같은 회로 BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const PUMP_AUXILIARY_REFERENCE_LIMITS = (
    S1=((5e-6, 6e-8, 5e-10), (6e-5, 1e-6, 3e-8), (8e-5, 9e-7, 3e-8)),
    S2=((2e-5, 3e-7, 7e-9), (4e-4, 8e-6, 3e-7), (4e-4, 9e-6, 3e-7)),
    V1=((3e-6, 3e-8, 3e-10), (3e-7, 2e-9, 3e-11), (2e-6, 2e-9, 2e-11)),
    V2=((3e-6, 3e-8, 3e-10), (2e-7, 2e-9, 2e-11), (3e-6, 2e-9, 5e-11)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). PC 측정 (2026-12-23) 최대의 4배를 올림했다.
const PUMP_AUXILIARY_SIMSCAPE_LIMITS = (S1=8e-8, S2=3e-7, V1=3e-10, V2=3e-10)

@testset "503f. 사판, 밸브판 오리피스 (IL) S1, S2, V1, V2" begin
    for name in PUMP_AUXILIARY_MODELS
        system = build_pump_auxiliary_system(name)
        reference = pump_auxiliary_reference(name)
        simscape = pump_auxiliary_simscape(name)
        if isnothing(simscape)
            println("PUMP_AUXILIARY $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(PUMP_AUXILIARY_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PUMP_AUXILIARY_END_S, n_steps=PUMP_AUXILIARY_STEPS)
                outputs = result.outputs["net"]
                reference_error = pump_auxiliary_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = pump_auxiliary_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(PUMP_AUXILIARY_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("PUMP_AUXILIARY %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
