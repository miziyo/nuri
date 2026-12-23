# 작업 176, 178: 기준점 블록, Neutral Port, 비례 밸브 작동기, 3상 병렬 구조, 스테핑 전동기의 철손처럼 다른 벤치마크에 Simscape 비교가 없던 블록을 기록과 비교한다.
# 사례와 회로는 benchmarks/compare/simscape_remaining.jl, simscape_electrical_rest5.jl과 같다. 기록이 없는 사례 (아직 식이 다름)는 이름을 적고 건너뛴다.
module RemainingBlocksBenchmark

using Printf
using Test

include(joinpath(@__DIR__, "compare", "simscape_remaining.jl"))
using .SimscapeRemaining: LIMIT, cases, compare_case, record_path
include(joinpath(@__DIR__, "compare", "simscape_electrical_rest5.jl"))
using .SimscapeElectricalRest5: METHODS

@testset "176 남은 블록 Simscape 비교" begin
    recorded = filter(item -> isfile(record_path(item[1])), cases())
    @test !isempty(recorded)
    for (name, system, factors) in recorded
        error = maximum(compare_case(name, system, factors).errors)
        @printf("REMAINING_BLOCKS %s BDF simscape=%.3e\n", name, error)
        @test error <= LIMIT
    end
    println("REMAINING_BLOCKS 기록 없음: ", join((item[1] for item in cases() if !isfile(record_path(item[1]))), ", "))
end

@testset "178 3상 병렬 구조와 철손 Simscape 비교" begin
    for (name, system, rows) in SimscapeElectricalRest5.cases(), (label, method) in METHODS
        error = SimscapeElectricalRest5.compare_case(name, system, rows, method).error
        @printf("REMAINING_BLOCKS %s %s simscape=%.3e\n", name, label, error)
        @test error <= LIMIT
    end
end

end
