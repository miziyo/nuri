# 작업 502i Air Muscle Actuator (G) 시험 모델 U1 (닫힌 근육, 열전도), U2 (긴 끝 정지 장치 접촉)를
# 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module AirMuscleBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("air_muscle_fixtures.jl")
using .AirMuscleFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 독립 기준해 (문서 식, DOPRI5 rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. U2는 정지 장치의 꺾인 힘 (접촉 순간 감쇠가 켜짐) 때문에 천천히 준다.
const AIR_MUSCLE_REFERENCE_LIMITS = (
    U1=((3e-6, 3e-8, 3e-10), (2e-5, 4e-7, 9e-9), (2e-5, 4e-7, 9e-9)),
    U2=((5e-5, 4e-7, 9e-9), (6e-5, 2e-6, 3e-8), (6e-5, 2e-6, 3e-8)))
# Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과 비교하는 한계 (rtol 1e-10). 측정 최대의 4배를 올림했다.
# 측정: U1 3.6e-9, U2 5.0e-9 (U2는 긴 끝 정지 장치에 101점 가운데 13점 닿는다).
const AIR_MUSCLE_SIMSCAPE_LIMITS = (U1=2e-8, U2=2e-8)

@testset "502i. Air Muscle Actuator (G) U1, U2" begin
    for name in AIR_MUSCLE_MODELS
        system = build_air_muscle_system(name)
        reference = air_muscle_reference(name)
        simscape = air_muscle_simscape(name)
        if isnothing(simscape)
            println("AIR_MUSCLE $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(AIR_MUSCLE_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=AIR_MUSCLE_END_S, n_steps=AIR_MUSCLE_STEPS)
                outputs = result.outputs["net"]
                reference_error = air_muscle_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = air_muscle_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(AIR_MUSCLE_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("AIR_MUSCLE %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
