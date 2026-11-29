# P1~P4의 기준해·Simscape 오차와 종료 사건 수를 검증한다.
module PhysicalSignalBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("signal_fixtures.jl")
using .SignalFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1 기준은 signal_prototype.jl의 닫힌 해와 BigFloat 해다.
# 한계는 DOPRI5, BDF, NDF의 순이며 각 방법에서 rtol 1e-6, 1e-8, 1e-10 순이다.
const REFERENCE_LIMITS = (
    P1=((1e-14, 1e-14, 1e-14), (1e-14, 1e-14, 1e-14), (1e-14, 1e-14, 1e-14)),
    P2=((4e-6, 7e-8, 1e-9), (2e-5, 3e-7, 5e-9), (2e-5, 4e-7, 5e-9)),
    P3=((2e-5, 2e-7, 3e-9), (6e-5, 4e-7, 6e-9), (6e-5, 3e-7, 5e-9)),
    P4=((2e-6, 2e-8, 2e-10), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 7e-9)),
)

# B3 기준 사건 수는 시제품의 DOPRI5 rtol 1e-10 실행에서 얻었다.
const EVENT_COUNTS = (P1=2, P2=7, P3=82, P4=2)

@testset "026. 물리 신호 모델 P1~P4" begin
    for name in ("P1", "P2", "P3", "P4")
        fixture = signal_fixture(name)
        system = fixture.build()
        reference = signal_reference(name)
        simscape = signal_reference(name; simscape=true)
        limits = getproperty(REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=fixture.stop_s, n_steps=100)
                outputs = signal_output_matrix(result, fixture)
                reference_error = signal_relative_error(outputs, reference.outputs)
                simscape_error = signal_relative_error(outputs, simscape.outputs)
                event_count = length(result.events)
                @printf("SIGNAL %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, label, rtol, reference_error, simscape_error, event_count)

                @test reference_error <= limits[method_index][tolerance_index]
                if rtol == 1e-10
                    # B2 기준 CSV는 simscape_signal.m으로 기록했다.
                    @test simscape_error <= (name == "P1" ? 1e-14 : 1e-8)
                    if method isa DormandPrince
                        @test event_count == getproperty(EVENT_COUNTS, Symbol(name))
                    end
                end
            end
        end
    end
end

end
