# 솔레노이드 A1, A2의 기준해·Simscape 출력 오차와 접촉 시각을 검사한다.
module ReluctanceActuatorBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("actuator_fixtures.jl")
using .ActuatorFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

# B1 기준은 actuator_prototype.jl의 128비트 BigFloat RK4 해다.
# 한계는 DOPRI5, BDF, NDF 순이며 각 방법에서 rtol 1e-6, 1e-8, 1e-10 순이다.
const REFERENCE_LIMITS = (
    A1=((6e-7, 5e-9, 5e-11), (2e-5, 3e-7, 3e-8), (2e-5, 2e-7, 3e-8)),
    A2=((3e-6, 2e-8, 3e-10), (7e-5, 1e-6, 3e-8), (2e-4, 2e-6, 3e-8)),
)

# B3에서 쓰는 접촉 시각은 A2 BigFloat 기준해의 걸음 내 이분법으로 구했다.
const A2_CONTACT_S = 4.707478321732e-3

@testset "릴럭턴스 힘 구동기 솔레노이드" begin
    for name in ("A1", "A2")
        system = build_actuator_system(name)
        reference = actuator_reference(name)
        simscape = actuator_reference(name; simscape=true)
        limits = getproperty(REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=actuator_stop_s(name), n_steps=100)
                outputs = result.outputs["net"]
                reference_error = actuator_relative_error(outputs, reference.outputs)
                simscape_error = actuator_relative_error(outputs, simscape.outputs)

                event_count = length(result.events)
                event_error_s = event_count == 1 ? abs(only(result.events).time_s - A2_CONTACT_S) : Inf
                event_label = name == "A1" ? "none" : @sprintf("%.9e", event_error_s)
                @printf("ACTUATOR %s %s rtol=%.0e reference=%.9e simscape=%.9e event_s=%s\n",
                    name, label, rtol, reference_error, simscape_error, event_label)

                @test reference_error <= limits[method_index][tolerance_index]
                if name == "A1"
                    @test event_count == 0
                end
                if rtol == 1e-10
                    # B2는 simscape_actuator.m의 기록과 비교해 상대 오차 3e-8을 한계로 쓴다.
                    @test simscape_error <= 3e-8
                    if name == "A2"
                        @test event_count == 1
                        @test event_error_s <= 1e-12
                    end
                end
            end
        end
    end
end

end
