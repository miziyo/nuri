# 부분 피벗팅, 분해 재사용, 입력 보존과 오류를 검사한다.

@testset "부분 피벗팅 LU 분해" begin
    small_matrix = [0.0 2.0 -1.0; 4.0 1.0 2.0; 1.0 -2.0 5.0]
    # 두 번째 행도 교환되어 이미 계산한 L의 첫 열이 함께 움직인다.
    @test lu_factorize(small_matrix).permutation == [2, 3, 1]
    large_matrix = [2.0 / (row + column) + (row == column ? 1.0 : 0.0)
        for row in 1:8, column in 1:8]
    for matrix in (small_matrix, large_matrix)
        N = size(matrix, 1)
        original_matrix = copy(matrix)
        factorization = lu_factorize(matrix)
        for offset in (1.0, -2.0, 0.5)
            right_hand_side = [offset + i^2 for i in 1:N]
            original_right_hand_side = copy(right_hand_side)
            exact = solve_dense(matrix, right_hand_side)
            solution = lu_solve(factorization, right_hand_side)
            @test solution isa Vector{Float64}
            @test maximum(abs, solution - exact) / maximum(abs, exact) < 1e-12
            @test right_hand_side == original_right_hand_side
        end
        @test matrix == original_matrix
    end
    @test_throws ArgumentError lu_factorize(zeros(2, 3))
    @test_throws ArgumentError lu_solve(lu_factorize(small_matrix), [1.0])
    @test_throws ArgumentError("singular matrix at pivot column 2") lu_factorize([1 2; 2 4])
end
