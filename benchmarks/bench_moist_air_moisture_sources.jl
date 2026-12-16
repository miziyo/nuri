# 습공기 체적실 습기 원천과 Moisture Source (MA5)를 독립 기준해와 Simscape 기록으로 검증한다.
module MoistAirMoistureBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("moist_air_basic_fixtures.jl")
using .MoistAirBasicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "059e3b. 습공기 습기 원천 MA5" begin
    system = build_moist_air_moisture_system()
    # 독립 기준해는 moist_air_basic_reference.m의 MA5 해 (ode89, RelTol 1e-13),
    # Simscape 기록은 ode15s (RelTol 1e-10, AbsTol 1e-13)다.
    reference = moist_air_basic_record("MA5"; simscape=false)
    simscape = moist_air_basic_record("MA5")
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=4.0, n_steps=MOIST_AIR_BASIC_STEPS)
            outputs = result.outputs["net"]
            reference_error = moist_air_basic_relative_error(outputs, reference.outputs)
            simscape_field = "-"
            if rtol == 1e-10
                simscape_error = moist_air_basic_relative_error(outputs, simscape.outputs)
                simscape_field = @sprintf("%.9e", simscape_error)
                @test simscape_error <= MOIST_AIR_MOISTURE_SIMSCAPE_LIMIT
            end
            @printf("MOIST_AIR_MOISTURE MA5 %s rtol=%.0e reference=%.9e simscape=%s\n",
                label, rtol, reference_error, simscape_field)
            @test reference_error <= MOIST_AIR_MOISTURE_REFERENCE_LIMITS[method_index][tolerance_index]
        end
    end
end

end
