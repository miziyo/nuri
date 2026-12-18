# 작업 500b 열액체 이음 T1을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module TLFittingsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("tl_fittings_fixtures.jl")
using .TLFittingsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생긴 뒤 측정값으로 정한다.
const TL_FITTINGS_SIMSCAPE_LIMIT = 1e-6

@testset "500b. 열액체 이음 T1" begin
    system = build_tl_fittings_system()
    # 시각마다 단열 직렬 사슬을 이분법으로 푼 기준해다.
    reference = tl_fittings_reference()
    simscape = tl_fittings_simscape()
    if isnothing(simscape)
        println("TL_FITTINGS T1 simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
    end
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=TL_FITTINGS_END_S, n_steps=TL_FITTINGS_STEPS)
            outputs = result.outputs["net"]
            reference_error = tl_fittings_relative_error(outputs, reference.outputs)
            simscape_field = "-"
            if rtol == 1e-10 && !isnothing(simscape)
                simscape_error = tl_fittings_relative_error(outputs, simscape.outputs)
                simscape_field = @sprintf("%.9e", simscape_error)
                @test simscape_error <= TL_FITTINGS_SIMSCAPE_LIMIT
            end
            @printf("TL_FITTINGS T1 %s rtol=%.0e reference=%.9e simscape=%s\n",
                label, rtol, reference_error, simscape_field)
            @test reference_error <= TL_FITTINGS_REFERENCE_LIMITS[method_index][tolerance_index]
        end
    end
end

end
