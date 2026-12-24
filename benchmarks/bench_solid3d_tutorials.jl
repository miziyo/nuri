# 196. 구조 해석 툴의 기본 예제 가운데 빨리 끝나는 것을 CalculiX와 견준다. 나머지는 long_structural_tutorials.jl에 있다.
using Test

include("structural_tutorials.jl")

@testset "196. 구조 기본 예제" begin
    @testset "$(name)" for (name, difference, tolerance) in StructuralTutorials.run_tutorials(; is_quick=true)
        @test difference <= tolerance
    end
end
