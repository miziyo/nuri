# 작업 501m 부분 충전 관 (TL) 시험 모델 TPF1 (잠김), TPF2 (잠김 → 드러남·넘침 → 부분 충전인 채 잠김)을
# 기준해 (같은 회로 BDF rtol 1e-12)와 Simscape 기록으로 검증한다.
module PartiallyFilledPipeTLBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("partially_filled_pipe_tl_fixtures.jl")
using .PartiallyFilledPipeTLFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해와의 한계 (유량·수위 상대 오차, b 온도 [K]). 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const PARTIALLY_FILLED_PIPE_TL_REFERENCE_LIMITS = (
    TPF1=(((4e-5, 9e-3), (7e-7, 1e-4), (2e-9, 3e-7)), ((6e-6, 2e-3), (2e-7, 2e-5), (2e-9, 3e-7)),
        ((6e-6, 2e-3), (2e-7, 3e-5), (2e-9, 3e-7))),
    TPF2=(((6e-4, 1e-2), (9e-6, 2e-4), (3e-8, 5e-8)), ((4e-4, 2e-3), (8e-6, 4e-5), (2e-7, 8e-7)),
        ((3e-4, 3e-3), (9e-6, 5e-5), (2e-7, 7e-7))))
# Simscape 기록과의 한계 (rtol 1e-10). 측정 최대 (TPF1 4.6e-9, 5.5e-7 K; TPF2 3.7e-8, 3.2e-6 K)의 4배를 올림했다.
# PC의 독립 적분 (포트 전도 무시)도 Simscape와 TPF1 5.0e-9, 5.4e-7 K, TPF2 3.6e-8, 3.2e-6 K로 같은 크기다.
const PARTIALLY_FILLED_PIPE_TL_SIMSCAPE_LIMITS = (TPF1=(2e-8, 3e-6), TPF2=(2e-7, 2e-5))

@testset "501m. 부분 충전 관 TPF1, TPF2 (TL)" begin
    for name in PARTIALLY_FILLED_PIPE_TL_MODELS
        system = build_partially_filled_pipe_tl_system(name)
        reference = partially_filled_pipe_tl_reference(name)
        simscape = partially_filled_pipe_tl_simscape(name)
        if isnothing(simscape)
            println("PARTIALLY_FILLED_PIPE_TL $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(PARTIALLY_FILLED_PIPE_TL_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PARTIALLY_FILLED_PIPE_TL_END_S,
                    n_steps=PARTIALLY_FILLED_PIPE_TL_STEPS)
                outputs = result.outputs["net"]
                flow_error, temperature_error = partially_filled_pipe_tl_errors(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    if !isnothing(simscape)
                        simscape_flow, simscape_temperature = partially_filled_pipe_tl_errors(outputs, simscape.outputs)
                        simscape_field = @sprintf("%.9e/%.9e", simscape_flow, simscape_temperature)
                        simscape_limits = getproperty(PARTIALLY_FILLED_PIPE_TL_SIMSCAPE_LIMITS, Symbol(name))
                        @test simscape_flow <= simscape_limits[1]
                        @test simscape_temperature <= simscape_limits[2]
                    end
                end
                @printf("PARTIALLY_FILLED_PIPE_TL %s %s rtol=%.0e reference=%.9e/%.9e simscape=%s\n", name, label, rtol,
                    flow_error, temperature_error, simscape_field)
                limit = limits[method_index][tolerance_index]
                @test flow_error <= limit[1]
                @test temperature_error <= limit[2]
            end
        end
    end
end

end
