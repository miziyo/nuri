# 작업 503 고정 용량 펌프·모터 (IL) 시험 모델 M1, M2를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module ILMachinesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("il_machines_fixtures.jl")
using .ILMachinesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 측정 최대 (M2 DOPRI5 9.4e-9)의 4배를 올림했다. M1은 1.2e-12다.
const IL_MACHINES_SIMSCAPE_LIMIT = 4e-8

@testset "503. 고정 용량 펌프·모터 (IL) M1, M2" begin
    for name in IL_MACHINES_MODELS
        system = build_il_machines_system(name)
        reference = il_machines_reference(name)
        simscape = il_machines_simscape(name)
        if isnothing(simscape)
            println("IL_MACHINES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(IL_MACHINES_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=IL_MACHINES_END_S, n_steps=IL_MACHINES_STEPS)
                outputs = result.outputs["net"]
                reference_error = il_machines_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = il_machines_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= IL_MACHINES_SIMSCAPE_LIMIT
                end
                @printf("IL_MACHINES %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol, reference_error,
                    simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
