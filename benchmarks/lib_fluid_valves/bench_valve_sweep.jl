# 작업 175: 밸브와 오리피스 블록을 하나씩 압력원 사이에 놓고 유량과 위치를 Simscape 기록과 비교한다.
# 사례와 회로는 benchmarks/compare/simscape_valve_sweep.jl과 같다. 기록이 없는 사례 (아직 식이 다르거나 풀리지 않음)는 이름을 적고 건너뛴다.
module FluidValveSweepBenchmark

using Printf
using Test

include(joinpath(@__DIR__, "..", "compare", "simscape_valve_sweep.jl"))
using .SimscapeValveSweep: LIMIT, compare_case, record_path, sweep_cases

@testset "175 밸브·오리피스 Simscape 비교" begin
    cases = sweep_cases()
    recorded = filter(item -> isfile(record_path(item)), cases)
    @test !isempty(recorded)
    for item in recorded
        error = maximum(compare_case(item).errors)
        @printf("FLUID_VALVE_SWEEP %s BDF simscape=%.3e\n", item["name"], error)
        @test error <= LIMIT
    end
    missing_names = [item["name"] for item in cases if !isfile(record_path(item))]
    println("FLUID_VALVE_SWEEP 기록 없음 ", length(missing_names), "개: ", join(missing_names, ", "))
end

end
