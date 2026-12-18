# 작업 320d: Fuel Cell Equivalent Circuit 모델 F1~F3을 기준해와 Simscape 기록에 비교한다.
module ElectricalFuelCellBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("fuel_cell_fixtures.jl")
using .ElectricalFuelCellFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 따로 쓴 조각 물 수지 식 (rtol 1e-12). 관측 최대 5.1e-10 (F3 BDF)의 약 4배.
const REFERENCE_LIMIT = 2e-9
# Simscape 한계: 표 보간과 상태 식이 같으면 풀이기 허용 오차 수준이어야 한다 (CSV 아직 없음).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_fuel_cell_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "320d Fuel Cell F1~F3" begin
    for name in FUEL_CELL_CASE_NAMES
        @testset "$name" begin
            case = FUEL_CELL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = fuel_cell_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = fuel_cell_case_system(name)
            # 회로망 출력은 인터페이스 출력 순서 그대로다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = fuel_cell_relative_error(outputs, reference)
                @printf("FUEL_CELL %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = fuel_cell_relative_error(outputs, simscape)
                    @printf("FUEL_CELL %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
