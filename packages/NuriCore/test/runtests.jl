using Test
using NuriCore

@testset "NuriCore" begin
    @testset "Error norms and convergence" begin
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
    end

    @testset "Case files and solver registry" begin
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
            for (text, missing) in (("[case]\nsolver = \"echo\"\n", "name"),
                                    ("[case]\nname = \"sample\"\n", "solver"))
                write(path, text)
                exception = try
                    load_case(path)
                    nothing
                catch error
                    error
                end
                @test exception isa ArgumentError
                @test occursin(missing, sprint(showerror, exception))
            end
            write(path, "[case]\nname = 1\nsolver = \"echo\"\n")
            @test_throws ArgumentError load_case(path)
            write(path, "[case]\nname = \"sample\"\nsolver = 1\n")
            @test_throws ArgumentError load_case(path)
            write(path, "title = \"missing table\"\n")
            @test_throws ArgumentError load_case(path)
        end
        exception = try
            run_case(Case("unknown", "not_registered", Dict{String,Any}()))
            nothing
        catch error
            error
        end
        @test exception isa ArgumentError
        @test occursin("echo", sprint(showerror, exception))
        register_solver!("test_callback", case -> case.name)
        @test run_case(Case("callback", "test_callback", Dict{String,Any}())) == "callback"
        @test issorted(available_solvers())
    end
end

@testset "Solver summaries" begin
    case = Case("sample", "echo", Dict{String,Any}("a" => 1))
    result = run_case(case)
    @test result_summary(case, result) == repr(MIME"text/plain"(), result)
    register_solver!("summary_test", case -> [1., 2.]; summary=result -> "sum = $(sum(result))")
    custom = Case("custom", "summary_test", Dict{String,Any}())
    @test result_summary(custom, run_case(custom)) == "sum = 3.0"
    register_solver!("summary_test", case -> 42)
    @test result_summary(custom, run_case(custom)) == "42"
end
