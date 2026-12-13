# 054 시운전: Nuri 측정과 MATLAB 측정을 번갈아 실행하고 결과를 요약한다.
# 사용: julia --project=. prototypes/054-trial-run/trial_alternating.jl <cycles> <output_dir>
#        julia prototypes/054-trial-run/trial_alternating.jl summary <output_dir>
# 한 회차는 trial_timing.jl 한 번과 trial_timing.m 한 번이다 (docs/timing-method.md의 번갈아 측정).
# 요약: 점 (예제, 허용 오차, 풀이기 쌍)마다 회차별 시간 비 (Nuri ÷ Simscape)의 중앙값.
#   Simscape 시간은 같은 회차의 grid와 native 중 짧은 쪽이다 (Simscape에 유리한 쪽).
#   정확도는 회차와 상관없으므로 첫 회차 값을 쓴다.

using Printf

const HERE = @__DIR__
const ROOT = normpath(joinpath(HERE, "..", ".."))
const PAIRS = [("bdf", "ode15s"), ("ndf", "ode15s"), ("dopri5", "ode45"), ("bdf", "daessc")]

function matlab_executable()
    if haskey(ENV, "MATLAB_EXE")
        return ENV["MATLAB_EXE"]
    end
    found = Sys.which("matlab")
    if !isnothing(found)
        return found
    end
    return "C:/Program Files/MATLAB/R2026a/bin/matlab.exe"
end

function run_cycles(cycles, output_dir)
    mkpath(output_dir)
    julia = Base.julia_cmd()
    folder = replace(HERE, '\\' => '/')
    for cycle in 1:cycles
        nuri_csv = joinpath(output_dir, "nuri_$cycle.csv")
        matlab_csv = replace(joinpath(output_dir, "matlab_$cycle.csv"), '\\' => '/')
        println("cycle $cycle: Nuri")
        run(`$julia --project=$ROOT --startup-file=no $(joinpath(HERE, "trial_timing.jl")) $nuri_csv`)
        println("cycle $cycle: MATLAB")
        statement = "addpath('$folder'); trial_timing('$matlab_csv');"
        run(`$(matlab_executable()) -batch $statement`)
    end
end

function read_rows(path)
    lines = readlines(path)
    rows = Dict{Tuple{String, String, Float64}, Tuple{Float64, Float64}}()
    for line in lines[2:end]
        problem, solver, tolerance, err, time_s = split(line, ",")
        rows[(problem, solver, parse(Float64, tolerance))] = (parse(Float64, err), parse(Float64, time_s))
    end
    return rows
end

function median_value(values)
    sorted = sort(values)
    n = length(sorted)
    if isodd(n)
        return sorted[(n + 1) ÷ 2]
    end
    return (sorted[n ÷ 2] + sorted[n ÷ 2 + 1]) / 2
end

function summary(output_dir)
    nuri_files = sort(filter(name -> startswith(name, "nuri_"), readdir(output_dir)))
    cycles = length(nuri_files)
    nuri = [read_rows(joinpath(output_dir, "nuri_$cycle.csv")) for cycle in 1:cycles]
    matlab = [read_rows(joinpath(output_dir, "matlab_$cycle.csv")) for cycle in 1:cycles]
    problems = sort(unique(key[1] for key in keys(nuri[1])))
    tolerances = sort(unique(key[3] for key in keys(nuri[1])); rev=true)
    @printf("%d회차\n", cycles)
    @printf("%-19s %-6s %-14s | %-9s %-9s | %-9s %-9s %-9s %-9s | %-7s %s\n", "예제", "tol", "쌍",
        "Nuri err", "Nuri s", "grid err", "grid s", "nat err", "nat s", "비 중앙", "1 초과")
    for problem in problems
        for tolerance in tolerances
            for (nuri_solver, matlab_solver) in PAIRS
                key = (problem, nuri_solver, tolerance)
                grid_key = (problem, matlab_solver, tolerance)
                native_key = (problem, "$matlab_solver+native", tolerance)
                if !haskey(nuri[1], key) || !haskey(matlab[1], grid_key)
                    continue
                end
                ratios = Float64[]
                for cycle in 1:cycles
                    simscape_s = min(matlab[cycle][grid_key][2], matlab[cycle][native_key][2])
                    push!(ratios, nuri[cycle][key][2] / simscape_s)
                end
                nuri_times = [nuri[cycle][key][2] for cycle in 1:cycles]
                grid_times = [matlab[cycle][grid_key][2] for cycle in 1:cycles]
                native_times = [matlab[cycle][native_key][2] for cycle in 1:cycles]
                @printf("%-19s %-6.0e %-14s | %-9.2e %-9.2e | %-9.2e %-9.2e %-9.2e %-9.2e | %-7.3f %d\n",
                    problem, tolerance, "$nuri_solver/$matlab_solver",
                    nuri[1][key][1], median_value(nuri_times),
                    matlab[1][grid_key][1], median_value(grid_times),
                    matlab[1][native_key][1], median_value(native_times),
                    median_value(ratios), count(>(1.0), ratios))
            end
        end
    end
end

if ARGS[1] == "summary"
    summary(ARGS[2])
else
    run_cycles(parse(Int, ARGS[1]), ARGS[2])
    summary(ARGS[2])
end
