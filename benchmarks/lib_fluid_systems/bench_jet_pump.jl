# 작업 503h 제트 펌프 (IL) 시험 모델 J1, J2를 기준해와 (있으면) Simscape 기록으로 검증한다.
module JetPumpBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("jet_pump_fixtures.jl")
using .JetPumpFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (같은 회로 BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const JET_PUMP_REFERENCE_LIMITS = (
    J1=((6e-6, 6e-8, 5e-10), (2e-6, 2e-8, 2e-10), (5e-6, 3e-8, 2e-10)),
    J2=((3e-6, 7e-8, 3e-10), (2e-6, 1e-8, 8e-11), (2e-6, 2e-8, 2e-10)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). PC 측정 (2026-12-23) 최대의 4배를 올림했다.
const JET_PUMP_SIMSCAPE_LIMITS = (J1=1e-9, J2=6e-10)

@testset "503h. 제트 펌프 (IL) J1, J2" begin
    for name in JET_PUMP_MODELS
        system = build_jet_pump_system(name)
        reference = jet_pump_reference(name)
        simscape = jet_pump_simscape(name)
        if isnothing(simscape)
            println("JET_PUMP $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(JET_PUMP_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=JET_PUMP_END_S, n_steps=JET_PUMP_STEPS)
                outputs = result.outputs["net"]
                reference_error = jet_pump_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = jet_pump_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(JET_PUMP_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("JET_PUMP %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
