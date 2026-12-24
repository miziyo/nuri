# 작업 402 방향 밸브 모델 D1, D2를 독립 기준해와 Simscape 기록으로 검증한다.
module DirectionalValves402Benchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("directional_valves_402_fixtures.jl")
using .DirectionalValves402Fixtures
include("simscape_model_records.jl")
using .SimscapeModelRecords

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "402. 방향 밸브 D1 (IL), D2 (H)" begin
    for name in DIRECTIONAL_402_MODELS
        system = build_directional_402_system(name)
        # 기준해: directional_valves_402_fixtures.jl의 손으로 쓴 상태 방정식, DOPRI5 rtol 1e-12.
        reference = directional_402_reference(name)
        limits = getproperty(DIRECTIONAL_402_REFERENCE_LIMITS, Symbol(name))
        end_s = getproperty(DIRECTIONAL_402_END_S, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol,
                    maximum_step_s=getproperty(DIRECTIONAL_402_MAXIMUM_STEP_S, Symbol(name)))
                result = simulate(system, method; t_end=end_s, n_steps=DIRECTIONAL_402_STEPS)
                error = directional_402_relative_error(result.outputs["net"], reference)
                @printf("DIRECTIONAL_402 %s %s rtol=%.0e reference=%.9e\n", name, label, rtol, error)
                @test error <= limits[method_index][tolerance_index]
                if rtol == last(TOLERANCES)
                    simscape_error = simscape_model_error("directional_valves_402_$name", result.outputs["net"])
                    @printf("DIRECTIONAL_402 %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
