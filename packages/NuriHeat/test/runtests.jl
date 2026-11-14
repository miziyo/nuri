# 삼중대각 풀이와 정상·비정상 열전도 API를 검증한다.
# 입력 오류, 셀 중심 이산화, 시간 적분 및 CLI 연결을 확인한다.

using Test
using NuriHeat
using NuriCore

@testset "NuriHeat" begin
    @testset "Thomas 풀이의 기준 해와 입력 보존" begin
        # 기준 해는 [1, 2, 3, 4]이며 절대 허용 오차는 작업 002의 1e-12다.
        lower, diag, upper = [-1., -1., -1.], [4., 4., 4., 4.], [-1., -1., -1.]
        rhs = [2., 4., 6., 13.]
        @test solve_tridiagonal(lower, diag, upper, rhs) ≈ [1., 2., 3., 4.] atol=1e-12 rtol=0
        @test rhs == [2., 4., 6., 13.]
        @test diag == [4., 4., 4., 4.]
    end
    @testset "격자와 열전도율 입력 오류" begin
        @test_throws ArgumentError UniformGrid1D(1., 1)
        @test_throws ArgumentError UniformGrid1D(0., 10)
        @test_throws ArgumentError UniformGrid1D(-1., 10)
        @test_throws ArgumentError UniformGrid1D(NaN, 10)
        @test_throws ArgumentError SteadyHeat1D(UniformGrid1D(1., 10), 0., x -> 0., 300., 400.)
        @test_throws ArgumentError SteadyHeat1D(UniformGrid1D(1., 10), -1., x -> 0., 300., 400.)
        @test_throws ArgumentError SteadyHeat1D(UniformGrid1D(1., 10), NaN, x -> 0., 300., 400.)
        # 기존 양수 검사는 +Inf를 허용하므로 부정을 풀어도 같은 범위를 보존한다.
        @test UniformGrid1D(Inf, 10).L == Inf
        @test SteadyHeat1D(UniformGrid1D(1., 10), Inf, x -> 0., 300., 400.).k == Inf
    end
    @testset "정상 열전도 API와 CLI" begin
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

include("rod_block.jl")

@testset "비정상 열전도 입력·이산화·CLI" begin
    grid = UniformGrid1D(1., 10)
    steady = SteadyHeat1D(grid, 1., x -> 0., 0., 0.)
    @test_throws ArgumentError TransientHeat1D(steady, NaN, x -> 0., 0.1, 20)
    @test_throws ArgumentError TransientHeat1D(steady, 1., x -> 0., NaN, 20)
    @test TransientHeat1D(steady, Inf, x -> 0., 0.1, 20).rho_c == Inf
    @test TransientHeat1D(steady, 1., x -> 0., Inf, 20).t_end == Inf
    for rho_c in (0., -1.)
        @test_throws ArgumentError TransientHeat1D(steady, rho_c, x -> 0., 0.1, 20)
    end
    for t_end in (0., -1.)
        @test_throws ArgumentError TransientHeat1D(steady, 1., x -> 0., t_end, 20)
    end
    for n_steps in (0, -1)
        @test_throws ArgumentError TransientHeat1D(steady, 1., x -> 0., 0.1, n_steps)
    end
    exception = try
        solve(TransientHeat1D(steady, 1., x -> sin(pi*x), 0.1, 10), ExplicitEuler())
        nothing
    catch caught_exception
        caught_exception
    end
    @test exception isa ArgumentError
    @test occursin("dt = 0.01", sprint(showerror, exception))
    @test occursin("0.005", sprint(showerror, exception))
    @test all(isfinite, solve(TransientHeat1D(steady, 1., x -> sin(pi*x), 0.1, 20), ExplicitEuler()))
    @test theta.((ExplicitEuler(), ImplicitEuler(), CrankNicolson())) == (0., 1., 0.5)
    lower, diag, upper, rhs = assemble(SteadyHeat1D(UniformGrid1D(1., 4), 1., x -> 0., 1., 2.))
    @test diag == [12., 8., 8., 12.]
    @test lower == upper == [-4., -4., -4.]
    @test rhs == [8., 0., 0., 16.]
    # 한 단계로 셀 중심의 초기값 표본과 θ 기법의 우변을 직접 검증한다.
    initial = cell_centers(grid).^2
    lower, diag, upper, rhs = assemble(steady)
    action = diag .* initial
    action[2:end] .+= lower .* initial[1:end-1]
    action[1:end-1] .+= upper .* initial[2:end]
    @test solve(TransientHeat1D(steady, 1., x -> x^2, 0.001, 1), ExplicitEuler()) ≈ initial .- 0.001/grid.dx .* action
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    path = joinpath(root, "examples", "heat1d_transient", "rod.toml")
    case = load_case(path)
    result = run_case(case)
    @test length(result) == 50
    @test result_summary(case, result) == "Cells: 50\nMinimum temperature [K]: $(minimum(result))\nMaximum temperature [K]: $(maximum(result))"
    for scheme in ("explicit_euler", "implicit_euler", "crank_nicolson")
        case.params["time"]["scheme"] = scheme
        case.params["time"]["n_steps"] = 1000
        @test all(isfinite, run_case(case))
    end
    case.params["time"]["scheme"] = "unknown"
    exception = try
        run_case(case)
        nothing
    catch caught_exception
        caught_exception
    end
    @test exception isa ArgumentError
    for scheme in ("explicit_euler", "implicit_euler", "crank_nicolson")
        @test occursin(scheme, sprint(showerror, exception))
    end
    cli = joinpath(root, "bin", "nuri.jl")
    @test !occursin("heat1d", read(cli, String))
    output = IOBuffer()
    process = run(pipeline(ignorestatus(`$(Base.julia_cmd()) --startup-file=no $cli run $path`), stdout=output, stderr=output))
    @test process.exitcode == 0
    @test occursin("Cells: 50", String(take!(output)))
end
