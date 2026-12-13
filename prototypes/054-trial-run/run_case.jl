# 054 시운전: 케이스 하나를 Nuri로 실행하고 출력 시계열을 CSV로 쓴다.
# 사용: julia --project=. prototypes/054-trial-run/run_case.jl <case.toml> <out.csv> [rtol atol]
# rtol, atol을 주면 케이스의 허용 오차 대신 쓴다 (정밀 비교용).

using NuriCore
using NuriNetwork
using NuriSystem
using TOML

function case_with_tolerances(case_path, relative_tolerance, absolute_tolerance)
    params = TOML.parsefile(case_path)
    params["simulation"]["relative_tolerance"] = relative_tolerance
    params["simulation"]["absolute_tolerance"] = absolute_tolerance
    temporary_path = tempname() * ".toml"
    open(temporary_path, "w") do io
        TOML.print(io, params)
    end
    return temporary_path
end

function write_outputs(path, result)
    names = sort(collect(keys(result.outputs)))
    header = ["t"]
    columns = Vector{Vector{Float64}}()
    push!(columns, collect(result.t))
    for name in names
        values = result.outputs[name]
        for row in 1:size(values, 1)
            push!(header, "$name:$row")
            push!(columns, vec(values[row, :]))
        end
    end
    open(path, "w") do io
        println(io, join(header, ","))
        for n in eachindex(result.t)
            println(io, join([repr(column[n]) for column in columns], ","))
        end
    end
end

function main(args)
    case_path = args[1]
    output_path = args[2]
    if length(args) >= 4
        case_path = case_with_tolerances(case_path, parse(Float64, args[3]), parse(Float64, args[4]))
    end
    case = load_case(case_path)
    result = run_case(case)
    write_outputs(output_path, result)
    println("written ", output_path, " (", length(result.t), " points)")
end

main(ARGS)
