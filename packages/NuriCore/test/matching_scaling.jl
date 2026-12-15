# 최대곱 매칭 척도의 성질 (항 ≤ 1, 매칭 항 = 1), 최적성, 검사 오류를 확인한다.

using Random: MersenneTwister, randn, rand

# 1..n의 모든 순열을 만든다 (작은 n의 완전 탐색용).
function all_permutations(n)
    if n == 1
        return [[1]]
    end
    result = Vector{Int}[]
    for shorter in all_permutations(n - 1), position in 1:n
        push!(result, vcat(shorter[1:position - 1], n, shorter[position:end]))
    end
    return result
end

@testset "058e. 최대곱 매칭 척도" begin
    # 유량 센서와 큰 저항의 망: 행 (KCL₁, KCL₂, 센서, 저항), 열 (p₁, p₂, q_센서, q_저항).
    for resistance in (1e10, 1e20)
        matrix = [0.0 0.0 -1.0 0.0; 0.0 0.0 1.0 -1.0; 1.0 -1.0 0.0 0.0; 0.0 1.0 0.0 -resistance]
        row_scales, column_scales = NuriCore.matching_scaling(matrix)
        scaled = LinearAlgebra.Diagonal(row_scales) * matrix * LinearAlgebra.Diagonal(column_scales)
        @test maximum(abs, scaled) <= 1 + 1e-14
        @test LinearAlgebra.cond(scaled) < 10
    end

    # 무작위 행렬: 모든 항 ≤ 1, 열마다 크기 1인 항, 매칭 곱 = 완전 탐색의 최댓값.
    random = MersenneTwister(58)
    for trial in 1:100
        N = rand(random, 2:5)
        matrix = [rand(random) < 0.4 ? randn(random) * 10.0^rand(random, -12:12) : 0.0 for row in 1:N, column in 1:N]
        for row in 1:N
            matrix[row, mod1(row + trial, N)] = randn(random) * 10.0^rand(random, -12:12)
        end
        row_scales, column_scales = NuriCore.matching_scaling(matrix)
        scaled = LinearAlgebra.Diagonal(row_scales) * matrix * LinearAlgebra.Diagonal(column_scales)
        @test maximum(abs, scaled) <= 1 + 1e-12
        @test all(column -> any(row -> abs(abs(scaled[row, column]) - 1) <= 1e-10, 1:N), 1:N)
        best = -Inf
        for permutation in all_permutations(N)
            if all(column -> matrix[permutation[column], column] != 0, 1:N)
                best = max(best, sum(column -> log(abs(matrix[permutation[column], column])), 1:N))
            end
        end
        # 매칭 항이 1이므로 ∏ |a_σ(j) j| = 1 / (∏ rᵢ ∏ cⱼ)다.
        matched = -sum(log, row_scales) - sum(log, column_scales)
        @test matched ≈ best atol = 1e-9 * max(1, abs(best))
    end

    @test_throws ArgumentError NuriCore.matching_scaling(zeros(2, 3))
    @test_throws ArgumentError NuriCore.matching_scaling([1.0 NaN; 0.0 1.0])
    @test_throws ArgumentError NuriCore.matching_scaling([1.0 0.0; 1.0 0.0])
    @test_throws ArgumentError NuriCore.matching_scaling([1.0 1.0; 0.0 0.0])
end
