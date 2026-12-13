# 056b의 독립 기준해, Simscape 출력 및 모드 전환 수를 검증한다.
module ScatteredLookupBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("scattered_lookup_fixtures.jl")
using .ScatteredLookupFixtures: SCATTERED_MODELS, SCATTERED_STOP_S, SCATTERED_STEPS,
    SCATTERED_REFERENCE_LIMITS, SCATTERED_SIMSCAPE_LIMITS, SCATTERED_EVENT_COUNTS,
    scattered_fixture, build_scattered_system, scattered_reference, scattered_output_matrix,
    scattered_relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "056b. 산포 조회 표 S1~S5" begin
    for name in SCATTERED_MODELS
        system = build_scattered_system(scattered_fixture(name))
        # B1은 MATLAB의 들로네 분할과 원시함수 적분, B2는 Simscape ode15s 기록을 쓴다.
        reference = scattered_reference(name)
        simscape = scattered_reference(name; simscape=true)
        reference_limits = getproperty(SCATTERED_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(SCATTERED_SIMSCAPE_LIMITS, Symbol(name))
        event_count = getproperty(SCATTERED_EVENT_COUNTS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=SCATTERED_STOP_S, n_steps=SCATTERED_STEPS)
                outputs = scattered_output_matrix(result)
                reference_error = scattered_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                events_field = "-"
                if rtol == 1e-10
                    simscape_error = scattered_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    events_field = string(length(result.events))
                    @test simscape_error <= simscape_limit
                    @test length(result.events) == event_count
                end
                @printf("SCATTERED_LOOKUP %s %s rtol=%.0e reference=%.9e simscape=%s events=%s\n",
                    name, label, rtol, reference_error, simscape_field, events_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
