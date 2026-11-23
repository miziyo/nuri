# RCM의 정렬과 색 묶음 차분을 5점 격자 구조에서 확인한다.

using SparseArrays: dropzeros!, sparse, spdiagm, nzrange, rowvals, nonzeros

function five_point_test_matrix(n)
    N = n * n
    horizontal = [i % n == 0 ? 0.0 : 1.0 for i in 1:(N - 1)]
    vertical = ones(N - n)
    matrix = spdiagm(-n => vertical, -1 => horizontal, 0 => fill(-4.0, N),
        1 => horizontal, n => vertical)
    return dropzeros!(matrix)
end

@testset "희소 패턴의 RCM과 띠폭" begin
    for n in (10, 30)
        matrix = five_point_test_matrix(n)
        N = n * n
        shuffle = [(7 * i) % N + 1 for i in 0:(N - 1)]
        original_indices = invperm(shuffle)
        shuffled = matrix[original_indices, original_indices]
        permutation = reverse_cuthill_mckee(shuffled)
        kl, ku = matrix_bandwidths(shuffled, permutation)
        @test kl <= n
        @test ku <= n
        @test permutation == reverse_cuthill_mckee(shuffled)
    end
    # 저장된 0과 비대칭 위치도 간선이다. {1,4,5}와 {2,3}이 연결 성분이다.
    disconnected = sparse([1, 4, 2], [4, 5, 3], zeros(3), 5, 5)
    permutation = reverse_cuthill_mckee(disconnected)
    @test permutation == [3, 2, 5, 4, 1]
    @test matrix_bandwidths(disconnected, permutation) == (1, 0)
    diagonal = spdiagm(0 => ones(5))
    @test reverse_cuthill_mckee(diagonal) == [5, 4, 3, 2, 1]
    @test matrix_bandwidths(diagonal, reverse_cuthill_mckee(diagonal)) == (0, 0)
    @test column_coloring(diagonal) == ones(Int, 5)
end

@testset "희소 야코비안의 열 묶음 차분" begin
    matrix = five_point_test_matrix(10)
    N = size(matrix, 1)
    colors = column_coloring(matrix)
    @test maximum(colors) <= 9
    @test colors == column_coloring(matrix)
    row_colors = [Int[] for row in 1:N]
    for column in 1:N
        for index in nzrange(matrix, column)
            push!(row_colors[rowvals(matrix)[index]], colors[column])
        end
    end
    @test all(allunique, row_colors)

    x = [(i - 20) / N for i in 1:N]
    original_x = copy(x)
    floor = [i / N for i in 1:N]
    residual(state) = matrix * state
    residual_at_x = residual(x)
    dense = finite_difference_jacobian(residual, x, residual_at_x; floor)
    jacobian = copy(matrix)
    calls = Ref(0)
    function counted_residual(state)
        calls[] += 1
        return residual(state)
    end
    @test finite_difference_jacobian!(jacobian, counted_residual, x, residual_at_x, colors; floor) === jacobian
    @test calls[] == maximum(colors)
    @test jacobian.colptr == matrix.colptr
    @test rowvals(jacobian) == rowvals(matrix)
    for column in 1:N
        for index in nzrange(matrix, column)
            @test nonzeros(jacobian)[index] == dense[rowvals(matrix)[index], column]
        end
    end
    @test x == original_x
    @test_throws ArgumentError finite_difference_jacobian!(jacobian, residual, x, residual_at_x, ones(Int, N))
end
