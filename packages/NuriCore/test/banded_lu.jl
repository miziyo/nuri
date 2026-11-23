# 띠 피벗팅의 순서와 여러 우변 풀이를 밀집 기준과 비교한다.

using Random: MersenneTwister, randn
using SparseArrays: sparse

@testset "띠 LU 부분 피벗팅" begin
    random = MersenneTwister(11)
    for (N, kl, ku) in ((40, 3, 1), (40, 1, 4), (60, 5, 5))
        matrix = zeros(N, N)
        for column in 1:N
            for row in max(1, column - ku):min(N, column + kl)
                matrix[row, column] = randn(random)
            end
            matrix[column, column] *= 0.01
        end
        original_matrix = copy(matrix)
        dense_factorization = lu_factorize(matrix)
        for input in (matrix, sparse(matrix))
            factorization = banded_lu_factorize(input, kl, ku)
            @test factorization.permutation == LinearAlgebra.lu(matrix).p
            @test factorization.permutation != collect(1:N)
            for _ in 1:3
                right_hand_side = randn(random, N)
                original_rhs = copy(right_hand_side)
                expected = lu_solve(dense_factorization, right_hand_side)
                solution = banded_lu_solve(factorization, right_hand_side)
                @test maximum(abs, solution - expected) / maximum(abs, expected) < 1e-10
                @test right_hand_side == original_rhs
            end
            @test input == original_matrix
        end
        @test matrix == original_matrix
    end

    dominant = [4.0 -1.0 0.0; 1.0 4.0 -1.0; 0.0 1.0 4.0]
    factorization = banded_lu_factorize(dominant, 1, 1)
    @test factorization.upper_fill == 1
    @test factorization.permutation == [1, 2, 3]
    # 첫 피벗이 둘째 행의 마지막 원소를 위로 옮기면서 위 띠폭이 하나 늘어난다.
    fill_matrix = [0.0 1.0 0.0; 2.0 1.0 3.0; 0.0 1.0 2.0]
    filled = banded_lu_factorize(fill_matrix, 1, 1)
    @test filled.upper_fill == 2
    @test banded_lu_solve(filled, [2.0, 13.0, 8.0]) == [1.0, 2.0, 3.0]
    @test_throws ArgumentError("A must be square") banded_lu_factorize(zeros(2, 3), 1, 1)
    @test_throws ArgumentError("matrix has an entry outside the band") banded_lu_factorize(dominant, 0, 1)
    @test_throws ArgumentError("matrix has an entry outside the band") banded_lu_factorize(sparse(dominant), 1, 0)
    @test_throws ArgumentError("singular matrix at pivot column 2") banded_lu_factorize([1 2; 2 4], 1, 1)
    @test_throws ArgumentError("bandwidths must be nonnegative integers") banded_lu_factorize(dominant, -1, 1)
    @test_throws ArgumentError("bandwidths must be nonnegative integers") banded_lu_factorize(dominant, 1, 0.5)
    @test_throws ArgumentError("b length must match A") banded_lu_solve(factorization, [1.0])
end
