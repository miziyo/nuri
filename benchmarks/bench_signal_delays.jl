# 지연과 주기 추정기 모델의 기준해, Simscape, 사건 수를 검증한다.
module SignalDelayBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("delay_fixtures.jl")
using .DelayFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1 기준은 delay_prototype.jl의 D1, D3 닫힌 해와 D2 BigFloat 단계법 해다.
# 각 행의 방법 순서는 DOPRI5, BDF, NDF, 각 방법의 허용 오차 순서는 TOLERANCES와 같다.
const REFERENCE_LIMITS = (
    D1=((2e-4, 2e-6, 2e-8), (4e-5, 6e-7, 1e-8), (4e-5, 5e-7, 1e-8)),
    D2=((4e-4, 2e-6, 7e-9), (2e-5, 2e-7, 6e-9), (2e-5, 2e-7, 4e-9)),
    D3=((2e-4, 2e-6, 3e-8), (2e-4, 3e-6, 5e-8), (2e-4, 3e-6, 5e-8)),
)

# B2 비교값은 simscape_delay.m의 ode15s 기록이다.
const SIMSCAPE_LIMITS = (D1=2e-3, D2=3e-4, D3=2e-2)
# B3 기준은 시제품의 DOPRI5 rtol 1e-10 실행이다.
const EVENT_COUNTS = (D1=6, D2=1, D3=9)

@testset "027a. 지연과 주기 추정기 모델 D1~D3" begin
    for name in ("D1", "D2", "D3")
        fixture = delay_fixture(name)
        system = fixture.build()
        reference = delay_reference(name)
        simscape = delay_reference(name; simscape=true)
        model = Symbol(name)
        limits = getproperty(REFERENCE_LIMITS, model)
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=fixture.stop_s, n_steps=100)
                outputs = delay_output_matrix(result, fixture)
                reference_error = delay_relative_error(outputs, reference.outputs)
                simscape_error = delay_relative_error(outputs, simscape.outputs)
                event_count = length(result.events)
                @printf("DELAY %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
