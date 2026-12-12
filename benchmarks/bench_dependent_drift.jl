# 작업 052의 기어 부하 사례와 CD1 출력 제약을 검증한다.

module DependentDriftBenchmarks

using Test, Printf
using NuriODE: BDF, NDF

include("gear_load_fixtures.jl")
using .GearLoadFixtures
using .GearLoadFixtures.GearFixtures: gear_records, gear_relative_error

@testset "종속 상태 어긋남" begin
    # D1: 051a와 같은 독립 ODE 기준해를 사용한다. 오차 한계와 사건 수는
    # 작업 052 명세 D1의 값이다 (시제품 측정: prototypes/052-dependent-drift/notes.md 2절).
    cases = (
        ("SL1", BDF, 3.1622776601683795e-5, 2e-4, 7),
        ("SL1", NDF, 1e-4, 6e-4, 7),
        ("SL1", NDF, 3.1622776601683795e-5, 2e-4, 7),
        ("ST1", BDF, 1e-5, 1.5e-4, 17),
        ("VE2", NDF, 1e-4, 4e-4, 2),
    )
    for (name, method_type, rtol, limit, event_count) in cases
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        records, result = gear_load_records(name, method)
        reference_error = gear_relative_error(gear_load_reference(name), records)
        events = length(result.events)
        @printf("DEPENDENT_DRIFT %s %s rtol=%.6e reference=%.9e events=%d\n",
            name, nameof(method_type), rtol, reference_error, events)
        @test reference_error <= limit
        @test events == event_count
    end

    # D2: CD1의 기어 운동학 0.2 ω₁ + ω₃ = 0을 기준으로 삼는다.
    # 출력의 상대 어긋남 한계 1e-14는 작업 052 명세 D2의 값이다 (시제품 측정: notes.md 5절).
    for (method_type, rtol) in ((BDF, 1e-4), (NDF, 1e-4), (BDF, 1e-6))
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        _, result = gear_records("CD1", method)
        outputs = result.outputs["net"]
        first_velocity_rad_s = view(outputs, 1, :)
        third_velocity_rad_s = view(outputs, 3, :)
        violation = maximum(abs, 0.2 .* first_velocity_rad_s .+ third_velocity_rad_s)
        relative_violation = violation / maximum(abs, first_velocity_rad_s)
        @printf("DEPENDENT_DRIFT CD1 %s rtol=%.6e violation=%.9e\n",
            nameof(method_type), rtol, relative_violation)
        @test relative_violation <= 1e-14
    end
end

end
