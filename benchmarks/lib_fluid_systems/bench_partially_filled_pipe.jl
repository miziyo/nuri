# 작업 501l 부분 충전 관 (IL) 시험 모델 PF1 (잠김), PF2 (잠김 → 드러남·넘침 → 잠김)을 기준해와 (있으면) Simscape 기록으로 검증한다.
module PartiallyFilledPipeBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("partially_filled_pipe_fixtures.jl")
using .PartiallyFilledPipeFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (블록 코드를 쓰지 않은 이분법 + RK4, Simscape와 3.1e-9)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const PARTIALLY_FILLED_PIPE_REFERENCE_LIMITS = (
    # PF1은 수위가 멈춘 대수 회로라 풀이기와 무관하다 (5.5e-16).
    PF1=((3e-15, 3e-15, 3e-15), (3e-15, 3e-15, 3e-15), (3e-15, 3e-15, 3e-15)),
    PF2=((5e-4, 5e-6, 5e-8), (2e-4, 4e-6, 1e-7), (2e-4, 4e-6, 8e-8)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 측정 최대 (PF1 5.1e-12, PF2 2.3e-8)의 4배를 올림했다.
const PARTIALLY_FILLED_PIPE_SIMSCAPE_LIMITS = (PF1=3e-11, PF2=1e-7)

@testset "501l. 부분 충전 관 PF1, PF2 (IL)" begin
    for name in PARTIALLY_FILLED_PIPE_MODELS
        system = build_partially_filled_pipe_system(name)
        reference = partially_filled_pipe_reference(name)
        simscape = partially_filled_pipe_simscape(name)
        if isnothing(simscape)
            println("PARTIALLY_FILLED_PIPE $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(PARTIALLY_FILLED_PIPE_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PARTIALLY_FILLED_PIPE_END_S, n_steps=PARTIALLY_FILLED_PIPE_STEPS)
                outputs = result.outputs["net"]
                reference_error = partially_filled_pipe_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = partially_filled_pipe_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(PARTIALLY_FILLED_PIPE_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("PARTIALLY_FILLED_PIPE %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
