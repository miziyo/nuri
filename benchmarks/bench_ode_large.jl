# MATLAB R2026a ode15s JPattern 기준으로 정확도, 띠폭, 색 수를 검사한다.

using NuriCore: reverse_cuthill_mckee, matrix_bandwidths, column_coloring

include("large_stiff_problems.jl")

function check_large_stiff_accuracy(entry, references, method_type, variant)
    differences = Float64[]
    for grid_index in entry.grid
        method = large_bdf_method(method_type, entry, grid_index)
        rtol = method.relative_tolerance
        state, stats = solve_large_benchmark(entry, method)
        scd, mescd = large_benchmark_accuracy(entry, state, rtol, method.absolute_tolerance)
        push!(differences, scd - references[(entry.name, entry.size, large_tolerance_key(rtol))])
        exponent = 4 + grid_index / entry.exponent_divisor
        if exponent == 4 || exponent == 6 || exponent == 8
            println("BDF large ", variant, " ", entry.name, " ", entry.size, " rtol=", rtol,
                " scd=", scd, " mescd=", mescd, " statistics=", stats)
        end
    end
    # 같은 허용 오차에서 ode15s NDF와 비교한다. 열전도의 평균 허용 차이는 −0.3이다.
    mean_difference = sum(differences) / length(differences)
    worst_difference = minimum(differences)
    println("BDF large ", variant, " ", entry.name, " ", entry.size, " mean scd difference: ",
        mean_difference, " worst scd difference: ", worst_difference)
    @test mean_difference >= (entry.name == "medakzo" ? -0.1 : -0.3)
    @test worst_difference >= -2.0
end

function check_large_stiff_structure(entry)
    pattern = entry.problem.jacobian_pattern
    bandwidths = matrix_bandwidths(pattern, reverse_cuthill_mckee(pattern))
    color_count = maximum(column_coloring(pattern))
    println("BDF large ", entry.name, " ", entry.size, " bandwidths=", bandwidths,
        " colors=", color_count)
    expected_bandwidth = entry.name == "medakzo" ? 2 : isqrt(entry.size)
    @test bandwidths == (expected_bandwidth, expected_bandwidth)
    @test color_count <= (entry.name == "medakzo" ? 5 : 9)
end

@testset "BDF large 정확도와 구조" begin
    references = Dict((row.name, row.size, row.tolerance) => row.scd
        for row in read_large_matlab_reference())
    for entry in large_stiff_benchmarks()
        @testset "$(entry.name) $(entry.size)" begin
            check_large_stiff_accuracy(entry, references, BDF, "bdf")
            check_large_stiff_accuracy(entry, references, NDF, "ndf")
            check_large_stiff_structure(entry)
        end
    end
end
