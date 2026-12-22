# 작업 502 작동기 (IL) 시험 모델 L1, L2, R1, R2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILActuatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_actuators_fixtures.jl")
using .ILActuatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). Simscape 기록이 생기면 측정값의 4배로 정한다.
const IL_ACTUATORS_SIMSCAPE_LIMIT = 1e-6

@testset "502. 작동기 (IL) L1, L2, R1, R2" begin
    for name in IL_ACTUATORS_MODELS
        system = build_il_actuators_system(name)
        reference = il_actuators_reference(name)
        simscape = il_actuators_simscape(name)
        if isnothing(simscape)
            println("IL_ACTUATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(IL_ACTUATORS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_ACTUATORS_END_S, n_steps=IL_ACTUATORS_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_actuators_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = il_actuators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= IL_ACTUATORS_SIMSCAPE_LIMIT
                end
                @printf("IL_ACTUATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
