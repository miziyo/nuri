# 196. 구조 해석 툴의 기본 예제 가운데 오래 걸리는 것 (약 6분, 메모리 10 GB)을 CalculiX와 견준다.
# 실행: julia -t auto --project=. benchmarks/long_structural_tutorials.jl
using Test

include("structural_tutorials.jl")

@testset "196. 구조 기본 예제 (오래 걸리는 것)" begin
    @testset "$(name)" for (name, difference, tolerance) in StructuralTutorials.run_tutorials(; is_quick=false)
        @test difference <= tolerance
    end
end
