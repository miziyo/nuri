using Test

const ROOT = dirname(@__DIR__)

@testset "Workspace packages" begin
    for package in sort(readdir(joinpath(ROOT, "packages")))
        tests = joinpath(ROOT, "packages", package, "test", "runtests.jl")
        isfile(tests) && include(tests)
    end
end

@testset "CLI acceptance" begin
    mktempdir() do directory
        case_path = joinpath(directory, "case with spaces.toml")
        write(case_path, "[case]\nname = \"cli_sample\"\nsolver = \"echo\"\n[parameters]\nlength_m = 1.0\n")
        cli = joinpath(ROOT, "bin", "nuri.jl")
        for (args, expected_code, expected_text) in (
            (["version"], 0, "0.1.0"),
            (["solvers"], 0, "echo"),
            (["run", case_path], 0, "cli_sample"),
            (["unknown"], 1, "Usage:"),
            (String[], 1, "Usage:"),
            (["run"], 1, "Usage:"))
            output = IOBuffer()
            command = `$(Base.julia_cmd()) --startup-file=no --project=$ROOT $cli $args`
            process = run(pipeline(ignorestatus(command), stdout=output, stderr=output))
            @test process.exitcode == expected_code
            @test occursin(expected_text, String(take!(output)))
        end
    end
end

@testset "Benchmark and report acceptance" begin
    output = IOBuffer()
    runner = joinpath(ROOT, "benchmarks", "run.jl")
    command = `$(Base.julia_cmd()) --startup-file=no --project=$ROOT $runner`
    process = run(pipeline(ignorestatus(command), stdout=output, stderr=output))
    @test process.exitcode == 0
    @test occursin("Observed orders:", String(take!(output)))
    @test isfile(joinpath(ROOT, "docs", "reports", "001-skeleton.md"))
end
