# 작업 405 압력 제어 밸브 모델 P1, P2를 독립 기준해와 Simscape 기록으로 검증한다.
module PressureControlValves405Benchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pressure_control_valves_405_fixtures.jl")
using .PressureControlValves405Fixtures
include("simscape_model_records.jl")
using .SimscapeModelRecords

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "405. 압력 제어 밸브 P1 (IL), P2 (H)" begin
    for name in PRESSURE_VALVES_405_MODELS
        system = build_pressure_valves_405_system(name)
        # 기준해: pressure_control_valves_405_fixtures.jl의 손으로 쓴 상태 방정식, DOPRI5 rtol 1e-12.
        reference = pressure_valves_405_reference(name)
        limits = getproperty(PRESSURE_VALVES_405_REFERENCE_LIMITS, Symbol(name))
        end_s = getproperty(PRESSURE_VALVES_405_END_S, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol,
                    maximum_step_s=getproperty(PRESSURE_VALVES_405_MAXIMUM_STEP_S, Symbol(name)))
                result = simulate(system, method; t_end=end_s, n_steps=PRESSURE_VALVES_405_STEPS)
                error = pressure_valves_405_relative_error(result.outputs["net"], reference)
                @printf("PRESSURE_VALVES_405 %s %s rtol=%.0e reference=%.9e\n", name, label, rtol, error)
                @test error <= limits[method_index][tolerance_index]
                if rtol == last(TOLERANCES)
                    simscape_error = simscape_model_error("pressure_control_valves_405_$name", result.outputs["net"])
                    @printf("PRESSURE_VALVES_405 %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
