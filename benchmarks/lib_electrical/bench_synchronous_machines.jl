# 작업 310b·310e: PMSM, Synchronous Reluctance Machine, BLDC 모델 M1~M4, B1~B3을 기준해와 Simscape 기록에 비교한다.
module ElectricalSynchronousMachinesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("synchronous_machines_fixtures.jl")
using .ElectricalSynchronousMachinesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 6.4e-9 (M3 BDF)의 약 1.6배. 기준해는 abc 좌표 식의 DOPRI5 rtol 1e-12다.
const REFERENCE_LIMIT = 1e-8
# BLDC (B1~B3): 사다리꼴 역기전력의 꺾인 점에서 DOPRI5 (rtol 1e-10) 오차가 커진다. 관측 최대 5.8e-8 (B3)의 약 2배.
const BLDC_REFERENCE_LIMIT = 1.2e-7
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_synchronous_machines_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310b·310e Electrical PMSM·SynRM·BLDC M1~M4, B1~B3" begin
    for name in MACHINE_CASE_NAMES
        @testset "$name" begin
            case = MACHINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = machine_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = machine_case_system(name)
            # 회로망 출력은 [i_a, i_b, ω, θ]다. 각은 비교하지 않는다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = machine_relative_error(outputs, reference)
                @printf("ELECTRICAL_SYNCHRONOUS_MACHINES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= (startswith(name, "B") ? BLDC_REFERENCE_LIMIT : REFERENCE_LIMIT)
                if simscape !== nothing
                    simscape_error = machine_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SYNCHRONOUS_MACHINES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
