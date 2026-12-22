# 작업 504c 기체-액체 탱크 시험 모델 GL1, GL2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module GasLiquidTanksBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("gas_liquid_tanks_fixtures.jl")
using .GasLiquidTanksFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). Simscape 기록이 생기면 측정값의 4배로 정한다.
const GAS_LIQUID_TANKS_SIMSCAPE_LIMIT = 1e-6

@testset "504c. 기체-액체 탱크 GL1, GL2" begin
    for name in GAS_LIQUID_TANKS_MODELS
        system = build_gas_liquid_tanks_system(name)
        reference = gas_liquid_tanks_reference(name)
        simscape = gas_liquid_tanks_simscape(name)
        if isnothing(simscape)
            println("GAS_LIQUID_TANKS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(GAS_LIQUID_TANKS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=GAS_LIQUID_TANKS_END_S, n_steps=GAS_LIQUID_TANKS_STEPS)
                outputs = result.outputs["net"]
                reference_error = gas_liquid_tanks_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = gas_liquid_tanks_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= GAS_LIQUID_TANKS_SIMSCAPE_LIMIT
                end
                @printf("GAS_LIQUID_TANKS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
