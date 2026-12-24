# 막대로 된 뼈대의 시험을 차례로 돌린다.
using Test

@testset "NuriThin3D" begin
    include("beam_test.jl")
    include("beam_case_test.jl")
end
