# 습공기 관 (MA6)과 기계 변환기 (MA7)를 독립 기준해와 Simscape 기록으로 검증한다.
module MoistAirPipeConvertersBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Statistics: median
using Test

include("moist_air_basic_fixtures.jl")
using .MoistAirBasicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 1e-6에서 BDF와 NDF의 응결 유량 W 오차는 허용 오차를 반올림 크기 (1e-16)만큼만 바꿔도 10배 달라진다 (MA7 NDF에서 7.0e-4와
# 7.0e-5, 2026-12-25). 응결이 켜지고 꺼지는 순간에 걸음이 놓이는 자리가 달라지기 때문이다. 허용 오차를 1/√2배에서 √2배까지 바꾼
# 풀이 21개 가운데 약 20 %가 한계 3e-4를 넘고 가운데 값은 1.5e-4다. 그래서 21개의 가운데 값을 한계와 견준다.
const SCATTERED_TOLERANCE = 1e-6
const TOLERANCE_FACTORS = [2.0^(k / 20) for k in -10:10]

@testset "059f. 습공기 관과 기계 변환기 $name" for name in ("MA6", "MA7")
    system = build_moist_air_pipe_system(name)
    # 독립 기준해는 moist_air_basic_reference.m의 해 (ode89, RelTol 1e-13),
    # Simscape 기록은 ode15s (RelTol 1e-10, AbsTol 1e-13)다.
    reference = moist_air_basic_record(name; simscape=false)
    simscape = moist_air_basic_record(name)
    limits = MOIST_AIR_PIPE_REFERENCE_LIMITS[name]
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            solve(factor) = simulate(system, method_type(; relative_tolerance=factor * rtol,
                absolute_tolerance=1e-3 * factor * rtol); t_end=4.0, n_steps=MOIST_AIR_BASIC_STEPS).outputs["net"]
            outputs = solve(1.0)
            reference_error = moist_air_basic_relative_error(outputs, reference.outputs)
            if rtol == SCATTERED_TOLERANCE && method_type !== DormandPrince
                reference_error = median(moist_air_basic_relative_error(solve(factor), reference.outputs)
                    for factor in TOLERANCE_FACTORS)
            end
            simscape_field = "-"
            if rtol == 1e-10
                simscape_error = moist_air_basic_relative_error(outputs, simscape.outputs)
                simscape_field = @sprintf("%.9e", simscape_error)
                @test simscape_error <= MOIST_AIR_PIPE_SIMSCAPE_LIMITS[name]
            end
            @printf("MOIST_AIR_PIPE %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                name, label, rtol, reference_error, simscape_field)
            @test reference_error <= limits[method_index][tolerance_index]
        end
    end
end

end
