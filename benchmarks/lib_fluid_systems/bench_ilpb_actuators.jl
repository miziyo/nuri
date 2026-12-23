# 작업 502f 위치 기반 작동기 (IL-PB) 시험 모델 P1 (단동), P2 (복동)을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILPBActuatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("ilpb_actuators_fixtures.jl")
using .ILPBActuatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 독립 기준해 (502 식, DOPRI5 rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다. 행정 끝의 꺾인 힘 때문에 BDF, NDF는 천천히 준다 (502 L1, L2와 같다).
const ILPB_ACTUATORS_REFERENCE_LIMITS = (
    P1=((8e-7, 6e-9, 7e-11), (1e-4, 5e-6, 2e-7), (3e-4, 5e-6, 2e-7)),
    P2=((6e-6, 6e-8, 5e-10), (7e-4, 2e-5, 6e-8), (2e-3, 1e-5, 3e-7)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생기면 측정 최대의 4배로 정한다.
const ILPB_ACTUATORS_SIMSCAPE_LIMITS = (P1=1e-5, P2=1e-5)

@testset "502f. 위치 기반 작동기 (IL-PB) P1, P2" begin
    for name in ILPB_ACTUATORS_MODELS
        system = build_ilpb_actuators_system(name)
        reference = ilpb_actuators_reference(name)
        simscape = ilpb_actuators_simscape(name)
        if isnothing(simscape)
            println("ILPB_ACTUATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(ILPB_ACTUATORS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=ILPB_ACTUATORS_END_S, n_steps=ILPB_ACTUATORS_STEPS)
                outputs = result.outputs["net"]
                reference_error = ilpb_actuators_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = ilpb_actuators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(ILPB_ACTUATORS_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("ILPB_ACTUATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
