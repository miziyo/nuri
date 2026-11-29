# V1을 독립 기준해와 Simscape 기록에 비교한다.
module VectorSignalBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("vector_fixtures.jl")
using .VectorFixtures

# B1 기준은 시제품 vector_prototype.jl의 닫힌 해와 128비트 BigFloat 해다.
# 각 방법의 오차 한계는 rtol 1e-6, 1e-8, 1e-10 순이다.
const TOLERANCES = (1e-6, 1e-8, 1e-10)
const METHODS = (
    ("DOPRI5", DormandPrince, (2e-5, 3e-7, 4e-9)),
    ("BDF", BDF, (2e-5, 4e-7, 9e-9)),
    ("NDF", NDF, (2e-5, 4e-7, 9e-9)),
)

@testset "028. 벡터 신호 모델 V1" begin
    system = build_v1()
    reference = vector_reference()
    simscape = vector_reference(; simscape=true)
    for (label, method_type, limits) in METHODS
        for (rtol, limit) in zip(TOLERANCES, limits)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=V1_STOP_S, n_steps=V1_STEPS)
            outputs = v1_outputs(result)
            reference_error = vector_relative_error(outputs, reference.outputs)
            simscape_error = vector_relative_error(outputs, simscape.outputs)
            @printf("VECTOR V1 %s rtol=%.0e reference=%.9e simscape=%.9e\n",
                label, rtol, reference_error, simscape_error)

            @test reference_error <= limit
            if rtol == 1e-10
                # B2 기준은 simscape_vector.m의 ode15s 기록이며 상대 차이 한계는 8e-9다.
                @test simscape_error <= 8e-9
            end
        end
    end
end

end
