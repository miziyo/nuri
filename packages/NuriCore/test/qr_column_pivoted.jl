# 열 피벗 QR의 계수, 영공간 잔차와 바탕의 열 노름을 확인한다.

using Random: MersenneTwister, randn

@testset "019. 열 피벗 QR 영공간" begin
    matrix = [1 2 3; 2 4 6; 1 0 1]
    basis = null_space(matrix)
    @test size(basis) == (3, 1)
    @test LinearAlgebra.norm(matrix * basis) <= 1e-14
    @test LinearAlgebra.norm(basis) ≈ 1.0

    nonsingular = [row == column ? 5.0 : 1.0 for row in 1:5, column in 1:5]
    @test size(null_space(nonsingular)) == (5, 0)
    @test null_space(zeros(3, 3)) == Matrix{Float64}(LinearAlgebra.I, 3, 3)
    rectangular = randn(MersenneTwister(19), 4, 6)
    basis = null_space(rectangular)
    @test size(basis) == (6, 2)
    @test LinearAlgebra.norm(rectangular * basis) <= 1e-12
end
