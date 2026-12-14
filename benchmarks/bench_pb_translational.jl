# 위치 기반 병진망을 독립 기준해와 Simscape 기록으로 검증한다.
module PBTranslationalBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pb_translational_fixtures.jl")
using .PBTranslationalFixtures: PB_MODELS, PB_STOP_S, PB_STEPS, PB_REFERENCE_LIMITS,
    PB_SIMSCAPE_LIMITS, build_pb_system, pb_translational_reference,
    pb_translational_output_matrix, pb_translational_relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "057b. 위치 기반 병진망 P1~P3" begin
    for name in PB_MODELS
        system = build_pb_system(name)
        # B1은 선형 ODE의 행렬 지수, B2는 Simscape ode15s 기록을 쓴다.
        # 두 한계는 명세의 시제품 오차를 기준으로 정한 표를 그대로 쓴다.
        reference = pb_translational_reference(name)
        simscape = pb_translational_reference(name; simscape=true)
        reference_limits = getproperty(PB_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(PB_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PB_STOP_S, n_steps=PB_STEPS)
                outputs = pb_translational_output_matrix(result, name)
                reference_error = pb_translational_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = pb_translational_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("PB_TRANSLATIONAL %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
