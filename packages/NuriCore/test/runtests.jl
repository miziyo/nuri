# 오차 노름, 케이스 로딩, 솔버 등록과 결과 요약을 검증한다.
# 잘못된 입력의 예외와 등록한 콜백의 실행 결과를 확인한다.

using Test
using NuriCore
import LinearAlgebra

include("nonlinear_solve.jl")
include("finite_difference.jl")
include("lu_factorization.jl")
include("qr_column_pivoted.jl")
include("matching_scaling.jl")
include("banded_lu.jl")
include("sparsity_pattern.jl")
include("block_triangular.jl")
include("auto_settings.jl")
include("time_signals.jl")

@testset "NuriCore" begin
    @testset "오차 노름과 관측 수렴 차수" begin
        @test l2_error([1.0, 3.0], [0.0, 1.0], [1.0, 3.0]) ≈ sqrt(13 / 4)
        @test linf_error([1.0, -3.0], [0.0, 1.0]) == 4.0
        @test l2_error([1.0], [1.0], [2.0]) == 0.0
        orders = observed_order([0.1, 0.05, 0.025], [1e-2, 2.5e-3, 6.25e-4])
        @test length(orders) == 2
        @test all(isapprox.(orders, [2.0, 2.0]; atol=1e-12, rtol=0))
        @test_throws ArgumentError observed_order(Float64[], Float64[])
        @test_throws ArgumentError observed_order([0.1], [0.01])
        @test_throws ArgumentError observed_order([0.1, 0.05], [0.01])
        @test_throws ArgumentError observed_order([0.1, 0.05], [0.01, 0.0])
        @test_throws ArgumentError observed_order([0.1, 0.05], [0.01, -0.01])
        @test_throws ArgumentError observed_order([0.1, 0.05], [0.01, NaN])
        @testset "격자 간격의 유효 범위" begin
            for spacing in (0.0, -0.05, Inf, -Inf, NaN)
                @test_throws ArgumentError observed_order([0.1, spacing], [0.01, 0.0025])
                @test_throws ArgumentError observed_order([spacing, 0.05], [0.01, 0.0025])
            end
            @test_throws ArgumentError observed_order([0.1, 0.1], [0.01, 0.0025])
            @test_throws ArgumentError observed_order([0.1, 0.05, 0.05], [0.01, 0.0025, 0.000625])
            # 비인접 간격의 중복은 허용하며 각 비율의 계산 순서를 보존한다.
            @test observed_order([0.1, 0.05, 0.1], [0.01, 0.0025, 0.01]) == [2.0, 2.0]
        end
    end

    @testset "케이스 로딩과 솔버 등록" begin
        mktempdir() do directory
            path = joinpath(directory, "case.toml")
            write(path, """
            title = "preserved"
            [case]
            name = "sample"
            solver = "echo"
            note = "also preserved"
            [material]
            density_kg_m3 = 1000.0
            """)
            case = load_case(path)
            @test !ismutabletype(Case)
            @test case.name == "sample"
            @test case.solver == "echo"
            @test case.params == Dict("title" => "preserved",
                "case" => Dict("note" => "also preserved"),
                "material" => Dict("density_kg_m3" => 1000.0))
            @test run_case(case) === case.params
            @test "echo" in available_solvers()
            @test available_solvers() isa Vector{String}
            @testset "케이스 필수 키 검증 1" begin
                text = "[case]\nsolver = \"echo\"\n"
                missing_key = "name"
                write(path, text)
                exception = try
                    load_case(path)
                    nothing
                catch caught_exception
                    caught_exception
                end
                @test exception isa ArgumentError
                @test occursin(missing_key, sprint(showerror, exception))
            end
            @testset "케이스 필수 키 검증 2" begin
                text = "[case]\nname = \"sample\"\n"
                missing_key = "solver"
                write(path, text)
                exception = try
                    load_case(path)
                    nothing
                catch caught_exception
                    caught_exception
                end
                @test exception isa ArgumentError
                @test occursin(missing_key, sprint(showerror, exception))
            end
            write(path, "[case]\nname = 1\nsolver = \"echo\"\n")
            @test_throws ArgumentError load_case(path)
            write(path, "[case]\nname = \"sample\"\nsolver = 1\n")
            @test_throws ArgumentError load_case(path)
            write(path, "title = \"missing table\"\n")
            @test_throws ArgumentError load_case(path)
        end
        exception = try
            run_case(Case("unknown", "not_registered", Dict{String, Any}()))
            nothing
        catch caught_exception
            caught_exception
        end
        @test exception isa ArgumentError
        @test occursin("echo", sprint(showerror, exception))
        register_solver!("test_callback", case -> case.name)
        @test run_case(Case("callback", "test_callback", Dict{String, Any}())) == "callback"
        @test issorted(available_solvers())
    end
end

@testset "부분 피벗팅 밀집 소거법" begin
    # 해 [1, 2, 3]을 각 행에 대입하면 우변 [14, 14, 17]을 얻는다.
    matrix = [1.0 2.0 3.0; 2.0 3.0 2.0; 3.0 1.0 4.0]
    right_hand_side = [14.0, 14.0, 17.0]
    original_matrix = copy(matrix)
    original_right_hand_side = copy(right_hand_side)
    @test maximum(abs.(solve_dense(matrix, right_hand_side) - [1.0, 2.0, 3.0])) < 1e-12
    @test matrix == original_matrix
    @test right_hand_side == original_right_hand_side
    @test solve_dense(matrix, right_hand_side) isa Vector{Float64}
    @test solve_dense([0 1; 2 3], [2, 8]) == [1.0, 2.0]
    @test_throws ArgumentError solve_dense([1 2; 2 4], [3, 6])
    @test_throws ArgumentError solve_dense(zeros(2, 2), zeros(2))
    @test_throws ArgumentError solve_dense(zeros(2, 3), zeros(2))
    @test_throws ArgumentError solve_dense(zeros(2, 2), zeros(3))
    matrix = [0.0 2.0 -1.0 1.0 3.0;
         4.0 1.0 2.0 -1.0 0.0;
         1.0 -2.0 5.0 2.0 1.0;
         2.0 0.0 1.0 6.0 -2.0;
         -1.0 1.0 0.0 2.0 7.0]
    right_hand_side = [1.0, -2.0, 3.0, 4.0, 5.0]
    @test maximum(abs.(solve_dense(matrix, right_hand_side) - matrix \ right_hand_side)) < 1e-12
end

@testset "기본·사용자 정의 결과 요약" begin
    case = Case("sample", "echo", Dict{String, Any}("a" => 1))
    result = run_case(case)
    @test result_summary(case, result) == repr(MIME"text/plain"(), result)
    register_solver!("summary_test", case -> [1., 2.]; summary=result -> "sum = $(sum(result))")
    custom = Case("custom", "summary_test", Dict{String, Any}())
    @test result_summary(custom, run_case(custom)) == "sum = 3.0"
    register_solver!("summary_test", case -> 42)
    @test result_summary(custom, run_case(custom)) == "42"
end

@testset "미등록 솔버의 결과 요약 오류" begin
    unknown_case = Case("unknown", "not_registered", Dict{String, Any}())
    exception = try
        result_summary(unknown_case, nothing)
        nothing
    catch caught_exception
        caught_exception
    end
    expected_message = "unknown solver $(repr(unknown_case.solver)); available solvers: $(join(available_solvers(), ", "))"
    @test exception isa ArgumentError && exception.msg == expected_message
end
