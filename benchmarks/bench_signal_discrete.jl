# 이산 원천과 가장자리 모델의 기준해, Simscape, 사건 수를 검증한다.
module SignalDiscreteBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("discrete_fixtures.jl")
using .DiscreteFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1 기준은 027b 시제품의 E1 구간별 닫힌 해와 E2 닫힌 해 및 BigFloat 이분법이다.
# 각 행의 방법 순서는 DOPRI5, BDF, NDF, 각 방법의 허용 오차 순서는 TOLERANCES와 같다.
const REFERENCE_LIMITS = (
    E1=((3e-7, 5e-9, 2e-10), (2e-5, 3e-7, 3e-9), (2e-5, 3e-7, 5e-9)),
    E2=((3e-6, 6e-8, 8e-10), (3e-5, 3e-7, 5e-9), (2e-5, 3e-7, 3e-9)),
)

# B2 비교값은 simscape_discrete.m의 ode15s 기록이다.
const SIMSCAPE_LIMITS = (E1=3e-9, E2=7e-9)
# B3 기준은 시제품의 DOPRI5 rtol 1e-10 실행이다.
const EVENT_COUNTS = (E1=88, E2=35)

@testset "027b. 이산 원천과 가장자리 모델 E1, E2" begin
    for name in ("E1", "E2")
        fixture = discrete_fixture(name)
        system = fixture.build()
        reference = discrete_reference(name)
        simscape = discrete_reference(name; simscape=true)
        model = Symbol(name)
        limits = getproperty(REFERENCE_LIMITS, model)
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=fixture.stop_s, n_steps=100)
                outputs = discrete_output_matrix(result, fixture)
                reference_error = discrete_relative_error(outputs, reference.outputs)
                simscape_error = discrete_relative_error(outputs, simscape.outputs)
                event_count = length(result.events)
                @printf("DISCRETE %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, label, rtol, reference_error, simscape_error, event_count)
                @test reference_error <= limits[method_index][tolerance_index]
                if rtol == 1e-10
                    @test simscape_error <= getproperty(SIMSCAPE_LIMITS, model)
                    if method isa DormandPrince
                        @test event_count == getproperty(EVENT_COUNTS, model)
                    end
                end
            end
        end
    end
end

end
