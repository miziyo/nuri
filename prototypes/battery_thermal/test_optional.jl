# CPU와 실제 OpenCL을 각각 호출해 해, 잔차와 열수지를 독립적으로 검증한다.
using Test
using LinearAlgebra
import NuriHeat3D as Heat
include("solve_optional.jl")
using .OptionalThermal

const source = joinpath(@__DIR__, "series4.toml")
const python = isempty(ARGS) ? "" : only(ARGS)

@testset "배터리 열전도 기본 경로와 실패 처리" begin
    op = thermal_operator(source; spacing_m=0.004)
    solution = solve_optional(op)
    @test solution.backend == :cpu
    small = solve_optional(op; mode=:auto, python=python)
    @test small.reason == :small_system
    absent = solve_optional(op; mode=:auto, minimum_nodes=1)
    @test absent.reason == :missing_python
    @test absent.solution.temperature_K == solution.solution.temperature_K
    @test_throws ArgumentError solve_optional(op; mode=:gpu)
    @test_throws ArgumentError solve_optional(op; mode=:bad)
    @test_throws ArgumentError solve_optional(op; mode=:auto, minimum_nodes=0)
    rhs = Heat.assemble_load(op, 0.0)
    @test_throws ArgumentError OptionalThermal.verify_return(op, rhs, fill(NaN, length(rhs)), 1)
    @test_throws ArgumentError OptionalThermal.verify_return(op, rhs, zeros(length(rhs)), 1)
    @test_throws ArgumentError OptionalThermal.verify_return(op, rhs, zeros(5), 1)
    @test_throws ArgumentError OptionalThermal.verify_return(op, rhs, solution.solution.free_temperature_K, 0)
    if !isempty(python)
        mktempdir() do folder
            invalid = joinpath(folder, "not_an_executable.txt")
            write(invalid, "기대하는 실행 실패")
            fallback = @test_logs (:warn, r"외부 풀이") solve_optional(op; mode=:auto, python=invalid, minimum_nodes=1)
            @test fallback.backend == :cpu
            @test fallback.reason == :external_failed
            @test fallback.solution.temperature_K == solution.solution.temperature_K
        end
    end
end

if !isempty(python)
    @testset "실제 GPU와 Julia 반복 풀이의 대조" begin
        for h in (0.004, 0.002, 0.001)
            op = thermal_operator(source; spacing_m=h)
            cpu = solve_optional(op)
            gpu = solve_optional(op; mode=:gpu, python=python)
            @test gpu.backend == :gpu
            @test gpu.reason == :verified
            delta_K = maximum(abs, gpu.solution.temperature_K - cpu.solution.temperature_K)
            @test delta_K < 1e-5
            @test gpu.solution.linear_stats.relative_residual < 1e-9
            boundary_W, heat_W = Heat.boundary_heat(gpu.solution)
            @test abs(heat_W + sum(boundary_W)) < 1e-6
            @test maximum(abs, Heat.link_heat(gpu.solution) - Heat.link_heat(cpu.solution)) < 1e-6
            selected = solve_optional(op; mode=:auto, python=python)
            @test selected.backend == (h == 0.001 ? :gpu : :cpu)
            println("OPTIONAL ", h, " ", selected.backend, " ", delta_K, " ", gpu.solution.linear_stats.relative_residual,
                " ", heat_W + sum(boundary_W))
            for run in 1:3
                cpu_s = @elapsed solve_optional(op)
                gpu_s = @elapsed solve_optional(op; mode=:gpu, python=python)
                println("TIME ", h, " ", run, " ", cpu_s, " ", gpu_s)
            end
            flush(stdout)
            GC.gc()
        end
    end
end
