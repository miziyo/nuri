# 작업 503g 압력 보상 펌프 (IL) 시험 모델 P1, P2, P3을 기준해와 (있으면) Simscape 기록으로 검증한다.
module PressureCompensatedPumpBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pressure_compensated_pump_fixtures.jl")
using .PressureCompensatedPumpFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# 기준해 (같은 회로 BDF rtol 1e-12)와의 한계. 열은 DOPRI5, BDF, NDF, 각 열은 rtol 1e-6, 1e-8, 1e-10.
# 측정 최대의 4배를 유효숫자 한 자리로 올림했다.
const PRESSURE_COMPENSATED_PUMP_REFERENCE_LIMITS = (
    P1=((6e-5, 6e-7, 5e-9), (2e-5, 2e-7, 2e-9), (3e-5, 6e-7, 2e-9)),
    P2=((3e-5, 3e-7, 2e-9), (7e-6, 7e-8, 2e-9), (2e-5, 2e-7, 3e-9)),
    P3=((6e-5, 6e-7, 5e-9), (3e-5, 2e-7, 2e-9), (1e-4, 2e-7, 5e-9)))
# Simscape 기록과 비교하는 한계 (rtol 1e-10). PC 측정 (2026-12-23) 최대의 4배를 올림했다.
const PRESSURE_COMPENSATED_PUMP_SIMSCAPE_LIMITS = (P1=5e-9, P2=3e-9, P3=5e-9)

@testset "503g. 압력 보상 펌프 (IL) P1, P2, P3" begin
    for name in PRESSURE_COMPENSATED_PUMP_MODELS
        system = build_pressure_compensated_pump_system(name)
        reference = pressure_compensated_pump_reference(name)
        simscape = pressure_compensated_pump_simscape(name)
        if isnothing(simscape)
            println("PRESSURE_COMPENSATED_PUMP $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(PRESSURE_COMPENSATED_PUMP_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PRESSURE_COMPENSATED_PUMP_END_S, n_steps=PRESSURE_COMPENSATED_PUMP_STEPS)
                outputs = result.outputs["net"]
                reference_error = pressure_compensated_pump_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = pressure_compensated_pump_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(PRESSURE_COMPENSATED_PUMP_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("PRESSURE_COMPENSATED_PUMP %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
