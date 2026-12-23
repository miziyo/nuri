# 작업 502d 회전 단동 작동기 (IL) 시험 모델 W1, W2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module RotatingActuatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("rotating_actuators_fixtures.jl")
using .RotatingActuatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 독립 기준해 (DOPRI5 rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. W1, W2는 같은 식이라 한계가 같다.
const ROTATING_ACTUATORS_REFERENCE_LIMITS = ((6e-5, 5e-7, 5e-10), (9e-6, 1e-7, 2e-9), (9e-6, 2e-7, 2e-9))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). Simscape 기록이 생기면 측정값의 4배로 정한다.
const ROTATING_ACTUATORS_SIMSCAPE_LIMIT = 1e-6

@testset "502d. 회전 단동 작동기 (IL) W1, W2" begin
    reference = rotating_actuators_reference()
    for name in ROTATING_ACTUATORS_MODELS
        system = build_rotating_actuators_system(name)
        simscape = rotating_actuators_simscape(name)
        if isnothing(simscape)
            println("ROTATING_ACTUATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=ROTATING_ACTUATORS_END_S, n_steps=ROTATING_ACTUATORS_STEPS)
                outputs = result.outputs["net"]
                reference_error = rotating_actuators_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = rotating_actuators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= ROTATING_ACTUATORS_SIMSCAPE_LIMIT
                end
                @printf("ROTATING_ACTUATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= ROTATING_ACTUATORS_REFERENCE_LIMITS[method_index][tolerance_index]
            end
        end
    end
end

end
