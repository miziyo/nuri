# 작업 311o: Battery Single Particle S1·S2를 기준해와 Simscape 기록에 비교한다.
module ElectricalBatterySingleParticleBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("battery_single_particle_fixtures.jl")
using .ElectricalBatterySingleParticleFixtures

# 모드 (충전/방전)는 전류 감시 함수 사건이다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 1.4e-10, BDF 3.7e-7 (S1 온도 상승분 기준, 전압은 4.2e-9)이다.
# 기준해는 같은 식을 따로 쓴 상미분 방정식의 DOPRI5 (rtol 1e-12) 풀이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-9, "BDF" => 1e-6)
# Simscape (R2026a) 기록과의 최대 오차는 DOPRI5 2.2e-9, BDF 3.7e-7이다 (PC 실행, OCV는 fixture 표).
const SIMSCAPE_LIMIT = 1e-6

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_battery_single_particle_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311o Electrical Battery Single Particle S1-S2" begin
    for name in SINGLE_PARTICLE_CASE_NAMES
        @testset "$name" begin
            case = SINGLE_PARTICLE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = single_particle_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = single_particle_case_system(name)
            # 회로망 출력은 [V, T]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = single_particle_relative_error(outputs, reference)
                @printf("ELECTRICAL_BATTERY_SINGLE_PARTICLE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = single_particle_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_BATTERY_SINGLE_PARTICLE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
