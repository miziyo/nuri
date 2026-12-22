# 작업 503d 가변 용량 펌프·모터 (TL) 시험 모델 W1, W2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module TLVariableMachinesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("tl_variable_machines_fixtures.jl")
using .TLVariableMachinesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 측정 최대 (W2 DOPRI5 1.3e-8)의 4배를 올림했다. W1은 2.4e-12다.
const TL_VARIABLE_MACHINES_SIMSCAPE_LIMIT = 6e-8

@testset "503d. 가변 용량 펌프·모터 (TL) W1, W2" begin
    for name in TL_VARIABLE_MACHINES_MODELS
        system = build_tl_variable_machines_system(name)
        reference = tl_variable_machines_reference(name)
        simscape = tl_variable_machines_simscape(name)
        if isnothing(simscape)
            println("TL_VARIABLE_MACHINES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(TL_VARIABLE_MACHINES_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=TL_VARIABLE_MACHINES_END_S, n_steps=TL_VARIABLE_MACHINES_STEPS)
                outputs = result.outputs["net"]
                reference_error = tl_variable_machines_relative_error(outputs, reference.outputs, name)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = tl_variable_machines_relative_error(outputs, simscape.outputs, name)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= TL_VARIABLE_MACHINES_SIMSCAPE_LIMIT
                end
                @printf("TL_VARIABLE_MACHINES %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol, reference_error,
                    simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
