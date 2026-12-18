# 작업 304e: NMOS·PMOS Capacitor 모델 M1, M2를 기준해와 Simscape 기록에 비교한다.
module ElectricalMOSCapacitorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("mos_capacitors_fixtures.jl")
using .ElectricalMOSCapacitorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 1.9e-9 (M2 DOPRI5)의 약 5배. 용량이 V_fb, V_th에서 꺾이거나
# 뛰어서 (저주파 반전 C_ox) 매끄러운 모델보다 오차가 크다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_mos_capacitors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "304e Electrical MOS Capacitor M1, M2" begin
    for name in MOS_CASE_NAMES
        @testset "$name" begin
            case = MOS_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = mos_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = mos_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = mos_relative_error(outputs, reference)
                @printf("ELECTRICAL_MOS_CAPACITORS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = mos_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_MOS_CAPACITORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
