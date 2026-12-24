# 막대와 껍질의 시험을 차례로 돌린다.
using Test

@testset "NuriThin3D" begin
    include("beam_test.jl")
    include("beam_case_test.jl")
    include("shell_test.jl")
    include("one_sided_test.jl")
    include("shell_case_test.jl")
end
