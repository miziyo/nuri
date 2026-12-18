# 작업 310i: Nonlinear Reluctance·Eddy Current 모델 R1~R3, E1~E2를 기준해와 Simscape 기록에 비교한다.
module ElectricalMagneticElementsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("magnetic_elements_fixtures.jl")
using .ElectricalMagneticElementsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 관측 최대 6.0e-9 (R1 DOPRI5)의 약 1.7배. 절대 허용 오차는 경우별 1e-17 (자속 1e-5 Wb 크기)이다.
# 맴돌이 (E1, E2)는 시간 상수 P G ≈ 1e-6 s로 강성이라 DOPRI5 (rtol 1e-10) 오차가 7.3e-7까지 커진다 (BDF는 4.7e-9).
# 그래서 E 경우의 DOPRI5 한계만 2e-6으로 둔다.
const STIFF_DOPRI_LIMIT = 2e-6
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_magnetic_elements_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310i Electrical Nonlinear Reluctance·Eddy Current" begin
    for name in MAGNETIC_CASE_NAMES
        @testset "$name" begin
            case = MAGNETIC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = magnetic_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = magnetic_case_system(name)
            # 회로망 출력은 [전류, 소자 자속]이다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=case.absolute_tolerance)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = magnetic_relative_error(outputs, reference)
                @printf("ELECTRICAL_MAGNETIC_ELEMENTS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= (startswith(name, "E") && label == "DOPRI5" ? STIFF_DOPRI_LIMIT : REFERENCE_LIMIT)
                if simscape !== nothing
                    simscape_error = magnetic_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_MAGNETIC_ELEMENTS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
