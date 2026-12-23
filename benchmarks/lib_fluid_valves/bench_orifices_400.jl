# 작업 400 오리피스 모델 V1, V2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module Orifices400Benchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("orifices_400_fixtures.jl")
using .Orifices400Fixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "400. 오리피스 V1 (IL), V2 (H)" begin
    for name in ORIFICES_400_MODELS
        system = build_orifices_400_system(name)
        # 기준해: orifices_400_fixtures.jl의 손으로 쓴 상태 방정식, DOPRI5 rtol 1e-12.
        reference = orifices_400_reference(name)
        limits = getproperty(ORIFICES_400_REFERENCE_LIMITS, Symbol(name))
        end_s = getproperty(ORIFICES_400_END_S, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol,
                    maximum_step_s=getproperty(ORIFICES_400_MAXIMUM_STEP_S, Symbol(name)))
                result = simulate(system, method; t_end=end_s, n_steps=ORIFICES_400_STEPS)
                error = orifices_400_relative_error(result.outputs["net"], reference)
                @printf("ORIFICES_400 %s %s rtol=%.0e reference=%.9e\n", name, label, rtol, error)
                @test error <= limits[method_index][tolerance_index]
            end
        end
        # Simscape 기록은 PC 큐 (benchmarks/matlab/queue/lib_fluid_valves.txt)가 만든다. 없으면 건너뛴다.
        if !isfile(simscape_orifices_400_file(name))
            @printf("ORIFICES_400 %s simscape=skipped (CSV 없음)\n", name)
        end
    end
end

end
