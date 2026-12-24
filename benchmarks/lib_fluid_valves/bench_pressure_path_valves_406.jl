# 작업 406 경로 압력 밸브 모델 C1, C2를 독립 기준해와 Simscape 기록으로 검증한다.
module PressurePathValves406Benchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pressure_path_valves_406_fixtures.jl")
using .PressurePathValves406Fixtures
include("simscape_model_records.jl")
using .SimscapeModelRecords

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "406. 경로 압력 밸브 C1 (IL), C2 (H)" begin
    for name in PATH_VALVES_406_MODELS
        system = build_path_valves_406_system(name)
        # 기준해: pressure_path_valves_406_fixtures.jl의 손으로 쓴 상태 방정식, DOPRI5 rtol 1e-12.
        reference = path_valves_406_reference(name)
        limits = getproperty(PATH_VALVES_406_REFERENCE_LIMITS, Symbol(name))
        end_s = getproperty(PATH_VALVES_406_END_S, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                # 최대 걸음 t_end/50 (Simscape 기본값과 같음): 셔틀이 닫혀 상태가 멈춘 동안 걸음이 커져
                # 공급 압력 혹을 건너뛰지 않게 한다.
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol,
                    maximum_step_s=end_s / 50)
                result = simulate(system, method; t_end=end_s, n_steps=PATH_VALVES_406_STEPS)
                error = path_valves_406_relative_error(result.outputs["net"], reference)
                @printf("PATH_VALVES_406 %s %s rtol=%.0e reference=%.9e\n", name, label, rtol, error)
                @test error <= limits[method_index][tolerance_index]
                if rtol == last(TOLERANCES)
                    simscape_error = simscape_model_error("pressure_path_valves_406_$name", result.outputs["net"])
                    @printf("PATH_VALVES_406 %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
