# Nuri 수치 핵심은 그대로 두고 3D 배터리의 정상 열전도 선형계만 선택적으로 외부에서 푼다.
module OptionalThermal

using LinearAlgebra
using SparseArrays
using TOML
import NuriCore
import NuriHeat3D as Heat
include("native_case.jl")
include("matrix_export.jl")
using .NativeModule
using .MatrixExport

export thermal_operator, solve_optional

"""
    thermal_operator(source; spacing_m=0.004)

1D 배터리 회로의 평균 발열을 옮겨 K T = F인 다부품 정상 열전도 연산자를 조립한다.
"""
function thermal_operator(source; spacing_m=0.004)
    case = NuriCore.load_case(source)
    assembly_case = native_module_case(case, case.params["thermal_layout"]; spacing_m=spacing_m)
    params = assembly_case.generated
    assembly, settings = Heat.heat_assembly_from_case(params)
    space = Heat.assembly_space(assembly, settings)
    operator = Heat.assemble_operator(assembly, space)
    Heat.check_temperature_level(assembly, operator.links)
    return operator
end

function verify_return(operator, rhs, temperature_K, steps)
    if length(temperature_K) != length(rhs) || !all(isfinite, temperature_K) || steps < 1
        throw(ArgumentError("외부에서 받은 해의 길이, 온도, 반복 횟수를 확인하세요."))
    end
    relative = norm(operator.stiffness * temperature_K - rhs) / norm(rhs)
    if !isfinite(relative) || relative > 1e-9
        throw(ArgumentError("외부 선형 풀이의 상대 잔차가 큽니다."))
    end
    report = Heat.LinearSolveStats(steps, relative, 0.0)
    expanded = Heat.expand_solution(operator.space, temperature_K)
    solution = Heat.HeatSolution(operator, temperature_K, expanded, report)
    boundary_W, source_W = Heat.boundary_heat(solution)
    error_W = abs(sum(boundary_W; init=0.0) + source_W)
    if !isfinite(error_W) || error_W > 1e-6 * max(1.0, abs(source_W))
        throw(ArgumentError("외부 선형 풀이의 열수지가 맞지 않습니다."))
    end
    return solution
end

function offload_columns(operator, columns, python)
    if !isfile(python)
        throw(ArgumentError("배정밀도 OpenCL을 쓸 파이썬 실행 파일을 지정하세요."))
    end
    worker = joinpath(@__DIR__, "external_cg.py")
    return mktempdir() do folder
        rhs = view(columns, :, 1)
        write_system(folder, operator.stiffness, rhs)
        if size(columns, 2) > 1
            write(joinpath(folder, "extra.bin"), view(columns, :, 2:size(columns, 2)))
        end
        open(joinpath(folder, "summary.toml"), "w") do stream
            TOML.print(stream, Dict("nodes" => length(rhs), "nonzeros" => nnz(operator.stiffness)))
        end
        command = `$python -B -X utf8 $worker $folder`
        log = IOBuffer()
        status = run(pipeline(ignorestatus(command), stdout=devnull, stderr=log))
        if !success(status)
            lines = split(strip(String(take!(log))), '\n')
            message = isempty(lines) ? "실행 오류" : last(lines)
            throw(ErrorException("OpenCL 외부 실행 실패. $(message)"))
        end
        result_file = joinpath(folder, "result.bin")
        if !isfile(result_file) || filesize(result_file) != sizeof(Float64) * length(columns)
            throw(ArgumentError("외부 온도 파일이 완전하지 않습니다."))
        end
        result_K = read!(result_file, Matrix{Float64}(undef, size(columns)))
        iterations = parse.(Int, readlines(joinpath(folder, "steps.txt")))
        if length(iterations) != size(columns, 2) || any(iterations .< 1) || !all(isfinite, result_K)
            throw(ArgumentError("외부 반복 횟수 또는 온도 배열의 크기가 다릅니다."))
        end
        for index in axes(columns, 2)
            values = view(result_K, :, index)
            right = view(columns, :, index)
            relative = norm(operator.stiffness * values - right) / norm(right)
            if !isfinite(relative) || relative > 1e-9
                throw(ArgumentError("외부 선형 풀이의 잔차가 큽니다."))
            end
        end
        return result_K, iterations
    end
end

function offload(operator, rhs, python)
    result_K, iterations = offload_columns(operator, reshape(rhs, :, 1), python)
    return verify_return(operator, rhs, vec(result_K), only(iterations))
end

"""
    solve_optional(operator; mode=:cpu, python="", minimum_nodes=100_000)

전지 모듈의 정상 선형계 K T = F만 푼다. 자동 선택은 최소 자유도 미만이면 CPU를 쓴다.
외부 결과는 Julia에서 ‖K T − F‖/‖F‖와 열수지를 다시 확인하고, 자동 선택에서 실패하면
원래 Nuri의 CPU 풀이로 되돌린다. 직접 GPU를 지정한 경우에는 실패를 알린다.
"""
function solve_optional(operator; mode=:cpu, python="", minimum_nodes=100_000)
    if mode ∉ (:cpu, :gpu, :auto) || !(minimum_nodes isa Int) || minimum_nodes < 1
        throw(ArgumentError("cpu, gpu, auto 중 하나와 양의 정수 기준을 정하세요."))
    end
    if mode == :cpu
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:requested)
    end
    if mode == :auto && size(operator.stiffness, 1) < minimum_nodes
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:small_system)
    end
    if mode == :auto && !isfile(python)
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:missing_python)
    end
    if Heat.radiation_terms(operator) !== nothing
        if mode == :gpu
            throw(ArgumentError("외부 시제품은 복사 없는 선형 정상 열전도만 지원합니다."))
        end
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:radiation)
    end
    rhs = Heat.assemble_load(operator, 0.0)
    if iszero(norm(rhs))
        if mode == :gpu
            throw(ArgumentError("영 하중은 CPU로 처리하세요."))
        end
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:zero_load)
    end
    try
        candidate = offload(operator, rhs, python)
        return (; solution=candidate, backend=:gpu, reason=:verified)
    catch problem
        if mode == :gpu || problem isa InterruptException || problem isa OutOfMemoryError
            rethrow()
        end
        @warn "외부 풀이 대신 Nuri에서 다시 계산합니다." reason=sprint(showerror, problem)
        return (; solution=Heat.solve_steady(operator), backend=:cpu, reason=:external_failed)
    end
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .OptionalThermal
    using TOML
    import NuriHeat3D as Heat
    if length(ARGS) ∉ 4:6
        error("solve_optional.jl 1D.toml 결과.toml 격자간격_m cpu|auto|gpu [파이썬경로] [자동전환최소자유도]")
    end
    if ispath(ARGS[2])
        error("새 결과 파일을 지정하세요.")
    end
    h = parse(Float64, ARGS[3])
    mode = Symbol(ARGS[4])
    python = length(ARGS) >= 5 ? ARGS[5] : ""
    threshold = length(ARGS) >= 6 ? parse(Int, ARGS[6]) : 100_000
    op = thermal_operator(ARGS[1]; spacing_m=h)
    result = solve_optional(op; mode=mode, python=python, minimum_nodes=threshold)
    solution = result.solution
    boundary_W, source_W = Heat.boundary_heat(solution)
    summary = Dict{String, Any}("backend" => string(result.backend), "reason" => string(result.reason),
        "nodes" => length(solution.free_temperature_K), "spacing_m" => h, "peak_K" => maximum(solution.temperature_K),
        "generated_W" => source_W, "balance_W" => source_W + sum(boundary_W; init=0.0),
        "iterations" => solution.linear_stats.iterations, "relative_residual" => solution.linear_stats.relative_residual)
    TOML.print(summary; sorted=true)
    open(ARGS[2], "w") do stream
        TOML.print(stream, summary; sorted=true)
    end
end
