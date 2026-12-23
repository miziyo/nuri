# 작업 505 유체 망 인터페이스 I1–I5를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module FluidInterfacesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("fluid_interfaces_fixtures.jl")
using .FluidInterfacesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생긴 뒤 측정값으로 정한다.
const FLUID_INTERFACES_SIMSCAPE_LIMIT = 1e-6

@testset "505. 유체 망 인터페이스 I1–I5" begin
    for name in FLUID_INTERFACES_MODELS
        system = build_fluid_interfaces_system(name)
        # 시각마다 인터페이스 식과 저항 법칙을 이분법으로 푼 기준해다.
        reference = fluid_interfaces_reference(name)
        simscape = fluid_interfaces_simscape(name)
        if isnothing(simscape)
            println("FLUID_INTERFACES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(FLUID_INTERFACES_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=FLUID_INTERFACES_END_S, n_steps=FLUID_INTERFACES_STEPS)
                outputs = result.outputs["net"]
                reference_error = fluid_interfaces_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = fluid_interfaces_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= FLUID_INTERFACES_SIMSCAPE_LIMIT
                end
                @printf("FLUID_INTERFACES %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
