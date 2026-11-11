using Test
using NuriHeat
using NuriCore

@testset "NuriHeat" begin
    @testset "Thomas algorithm" begin
        # Known solution [1, 2, 3, 4], absolute tolerance from task 002.
        lower, diag, upper = [-1., -1., -1.], [4., 4., 4., 4.], [-1., -1., -1.]
        rhs = [2., 4., 6., 13.]
        @test solve_tridiagonal(lower, diag, upper, rhs) ≈ [1., 2., 3., 4.] atol=1e-12 rtol=0
        @test rhs == [2., 4., 6., 13.]
        @test diag == [4., 4., 4., 4.]
    end
    @testset "Input validation" begin
        @test_throws ArgumentError UniformGrid1D(1., 1)
        @test_throws ArgumentError UniformGrid1D(0., 10)
        @test_throws ArgumentError UniformGrid1D(-1., 10)
        @test_throws ArgumentError SteadyHeat1D(UniformGrid1D(1., 10), 0., x -> 0., 300., 400.)
        @test_throws ArgumentError SteadyHeat1D(UniformGrid1D(1., 10), -1., x -> 0., 300., 400.)
    end
    @testset "API and CLI" begin
        root = normpath(joinpath(@__DIR__, "..", "..", ".."))
        case_path = joinpath(root, "examples", "heat1d_steady", "rod.toml")
        @test "heat1d_steady" in available_solvers()
        temperature_K = run_case(load_case(case_path))
        @test length(temperature_K) == 50
        @test temperature_K ≈ 300 .+ 100 .* cell_centers(UniformGrid1D(1., 50)) atol=1e-10 rtol=0
        output = IOBuffer()
        command = `$(Base.julia_cmd()) --startup-file=no $(joinpath(root, "bin", "nuri.jl")) run $case_path`
        process = run(pipeline(ignorestatus(command), stdout=output, stderr=output))
        @test process.exitcode == 0
        text = String(take!(output))
        @test occursin("Cells: 50", text)
        @test occursin("Minimum temperature [K]:", text)
        @test occursin("Maximum temperature [K]:", text)
    end
end
