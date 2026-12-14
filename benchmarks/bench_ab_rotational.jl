# 각도 기반 회전망을 독립 기준해와 Simscape 기록으로 검증한다.
module ABRotationalBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("ab_rotational_fixtures.jl")
using .ABRotationalFixtures: AB_ROTATIONAL_MODELS, AB_ROTATIONAL_STOP_S, AB_ROTATIONAL_STEPS,
    AB_REFERENCE_LIMITS, AB_SIMSCAPE_LIMITS, build_ab_rotational_system, ab_rotational_reference,
    ab_rotational_output_matrix, ab_rotational_relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "057a. 각도 기반 회전망 A1~A3" begin
    for name in AB_ROTATIONAL_MODELS
        system = build_ab_rotational_system(name)
        # B1은 선형 ODE의 행렬 지수, B2는 Simscape ode15s 기록을 쓴다.
        # 한계는 명세의 시제품 오차를 기준으로 정한 표를 그대로 쓴다.
        reference = ab_rotational_reference(name)
        simscape = ab_rotational_reference(name; simscape=true)
        reference_limits = getproperty(AB_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(AB_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=AB_ROTATIONAL_STOP_S, n_steps=AB_ROTATIONAL_STEPS)
                outputs = ab_rotational_output_matrix(result, name)
                reference_error = ab_rotational_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = ab_rotational_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("AB_ROTATIONAL %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
