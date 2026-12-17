# 작업 500c 기체·습공기 이음 G1, M1을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module GasMoistAirFittingsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("gas_moist_air_fittings_fixtures.jl")
using .GasMoistAirFittingsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생긴 뒤 측정값으로 정한다.
const GAS_MOIST_AIR_FITTINGS_SIMSCAPE_LIMIT = 1e-6

@testset "500c. 기체·습공기 이음 G1, M1" begin
    for name in GAS_MOIST_AIR_FITTINGS_MODELS
        system = build_gas_moist_air_fittings_system(name)
        # 시각마다 단열 직렬 사슬을 이분법으로 푼 기준해다.
        reference = gas_moist_air_fittings_reference(name)
        simscape = gas_moist_air_fittings_simscape(name)
        if isnothing(simscape)
            println("GAS_MOIST_AIR_FITTINGS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(GAS_MOIST_AIR_FITTINGS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=GAS_MOIST_AIR_FITTINGS_END_S, n_steps=GAS_MOIST_AIR_FITTINGS_STEPS)
                outputs = result.outputs["net"]
                reference_error = gas_moist_air_fittings_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = gas_moist_air_fittings_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= GAS_MOIST_AIR_FITTINGS_SIMSCAPE_LIMIT
                end
                @printf("GAS_MOIST_AIR_FITTINGS %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
