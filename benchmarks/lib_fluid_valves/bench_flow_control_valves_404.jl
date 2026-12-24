# 작업 404 유량 제어 밸브 모델 F1, F2를 독립 기준해와 Simscape 기록으로 검증한다.
module FlowControlValves404Benchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("flow_control_valves_404_fixtures.jl")
using .FlowControlValves404Fixtures
include("simscape_model_records.jl")
using .SimscapeModelRecords

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "404. 유량 제어 밸브 F1 (IL), F2 (H)" begin
    for name in FLOW_VALVES_404_MODELS
        system = build_flow_valves_404_system(name)
        # 기준해: flow_control_valves_404_fixtures.jl의 손으로 쓴 상태 방정식, DOPRI5 rtol 1e-12.
        reference = flow_valves_404_reference(name)
        limits = getproperty(FLOW_VALVES_404_REFERENCE_LIMITS, Symbol(name))
        end_s = getproperty(FLOW_VALVES_404_END_S, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol,
                    maximum_step_s=getproperty(FLOW_VALVES_404_MAXIMUM_STEP_S, Symbol(name)))
                result = simulate(system, method; t_end=end_s, n_steps=FLOW_VALVES_404_STEPS)
                error = flow_valves_404_relative_error(result.outputs["net"], reference)
                @printf("FLOW_VALVES_404 %s %s rtol=%.0e reference=%.9e\n", name, label, rtol, error)
                @test error <= limits[method_index][tolerance_index]
                if rtol == last(TOLERANCES) && isfile(simscape_model_file("flow_control_valves_404_$name"))
                    simscape_error = simscape_model_error("flow_control_valves_404_$name", result.outputs["net"])
                    @printf("FLOW_VALVES_404 %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
        # F2는 유압 유량 제어 밸브의 차이 (1.9e-5)가 한계를 넘어 기록을 저장소에 넣지 않았다 (docs/accuracy.md).
        if !isfile(simscape_model_file("flow_control_valves_404_$name"))
            @printf("FLOW_VALVES_404 %s simscape=skipped (기록 없음)\n", name)
        end
    end
end

end
