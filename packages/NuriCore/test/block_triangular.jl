# 구조 매칭, BLT 순서, 블록별 분해 결과와 할당을 확인한다.
using Random: MersenneTwister, randperm, randn
using SparseArrays: sparse, spdiagm, nzrange, rowvals, nonzeros

@testset "022. 1. 최대 매칭" begin
    pattern = sparse([3, 5, 1, 2, 4], 1:5, zeros(5), 5, 5)
    @test maximum_matching(pattern) == [3, 5, 1, 2, 4]
    @test maximum_matching(sparse([1, 2, 1], [1, 1, 2], ones(3), 2, 2)) == [2, 1]
    deficient = sparse([1, 2, 3, 3], [1, 1, 2, 3], ones(4), 3, 3)
    @test count(iszero, maximum_matching(deficient)) == 1
end

function test_blt_order(pattern, column_match, blocks)
    block_numbers = zeros(Int, length(column_match))
    row_numbers = similar(block_numbers)
    for (number, columns) in enumerate(blocks)
        for column in columns
            block_numbers[column] = number
            row_numbers[column_match[column]] = number
        end
    end
    for column in eachindex(column_match)
        for position in nzrange(pattern, column)
            @test row_numbers[rowvals(pattern)[position]] >= block_numbers[column]
        end
    end
end

@testset "022. 2. 풀이 순서" begin
    random = MersenneTwister(22)
    pattern = spdiagm(0 => ones(50), -1 => ones(49))
    for row in 3:50, column in 1:(row - 2)
        if rand(random) < 0.1
            pattern[row, column] = 1.0
        end
    end
    order = randperm(random, 50)
    shuffled = pattern[order, order]
    matched, blocks = block_triangular_form(shuffled)
    @test length.(blocks) == ones(Int, 50)
    test_blt_order(shuffled, matched, blocks)

    cycle = sparse([1, 2, 3, 4, 1, 2, 3, 4], [1, 2, 3, 4, 2, 3, 1, 1], ones(8), 4, 4)
    matched, blocks = block_triangular_form(cycle)
    @test length.(blocks) == [3, 1]
    test_blt_order(cycle, matched, blocks)
    deficient = sparse([1], [1], [1.0], 2, 2)
    @test_throws "structurally singular" block_triangular_form(deficient)
end

function test_blt_allocations(factorization, matrix, rhs, solution)
    factorize_block_triangular!(factorization, matrix)
    block_triangular_solve!(solution, factorization, rhs)
    @test (@allocated factorize_block_triangular!(factorization, matrix)) == 0
    @test (@allocated block_triangular_solve!(solution, factorization, rhs)) == 0
end

@testset "022. 3. 스칼라·조밀·띠 LU" begin
    random = MersenneTwister(22)
    matrix = spdiagm(0 => 8 .+ rand(random, 300))
    for row in 20:24, column in 20:24
        if row != column
            matrix[row, column] = randn(random)
        end
    end
    for row in 71:219
        matrix[row, row - 1] = rand(random)
        matrix[row - 1, row] = rand(random)
    end
    for row in (20, 25, 69, 70, 220, 300)
        matrix[row, row - 1] = randn(random)
    end
    order = randperm(random, 300)
    shuffled = matrix[order, order]
    factorization = BlockTriangularLU(shuffled)
    @test any(>(0), factorization.execution)
    @test any(block -> block.factorization isa LUFactorization, factorization.coupled_blocks)
    @test any(block -> block.factorization isa BandedLUFactorization, factorization.coupled_blocks)
    @test sort(length.(factorization.blocks))[end-1:end] == [5, 150]
    @test factorize_block_triangular!(factorization, shuffled)
    rhs = randn(random, 300)
    solution = zeros(300)
    expected = lu_solve(lu_factorize(Matrix(shuffled)), rhs)
    @test block_triangular_solve!(solution, factorization, rhs) === solution
    @test LinearAlgebra.norm(solution - expected) <= 1e-12 * LinearAlgebra.norm(expected)
    test_blt_allocations(factorization, shuffled, rhs, solution)
end

@testset "022. 4. 특이 피벗과 구조 불일치" begin
    coupled = sparse([1.0 -1.0; 1.0 -1.0])
    @test !factorize_block_triangular!(BlockTriangularLU(coupled), coupled)
    scalar = sparse([1], [1], [0.0], 1, 1)
    factorization = BlockTriangularLU(scalar)
    @test !factorize_block_triangular!(factorization, scalar)
    @test_throws ArgumentError factorize_block_triangular!(factorization, sparse(zeros(1, 1)))

    # 059b: 피벗은 블록 전체가 아니라 그 열의 최대값과 비교한다. 열 크기가 1e14 다른 정칙 행렬
    # (det = 99)은 분해되어야 한다. 예전 기준 (1e-12 · 1e8 = 1e-4 > U₂₂ = 9.9e-7)은 특이로 판정했다.
    scaled = sparse([1e8 1.0; 1.0 1e-6])
    factorization = BlockTriangularLU(scaled)
    @test factorize_block_triangular!(factorization, scaled)
    solution = zeros(2)
    block_triangular_solve!(solution, factorization, [1e8 + 1.0, 1.0 + 1e-6])
    @test solution ≈ [1.0, 1.0] rtol = 1e-12
end
