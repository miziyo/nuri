# 검토용 입력을 표준 Nuri 케이스로 만들고 파일을 다시 읽어 해석한다.
using NuriHeat3D
using SparseArrays
using LinearAlgebra
using TOML
include("native_case.jl")
include("matrix_export.jl")
using .MatrixExport
using .NativeModule
using .NativeModule.ModuleThermal

function prepare_input(source, target, spacing_m)
    data = TOML.parsefile(source)
    if !haskey(data, "case")
        return write_module_case(source, target; spacing_m=spacing_m)
    end
    converted = convert_native(source, target; spacing_m=spacing_m)
    trace = converted.trace
    open(joinpath(dirname(target), "trace.csv"), "w") do stream
        println(stream, "time_s,cell,current_A,heat_W")
        for index in eachindex(trace.time_s)
            for name in sort(collect(keys(trace.power_W)))
                println(stream, join((trace.time_s[index], name, trace.current_A[name][index], trace.power_W[name][index]), ","))
            end
        end
    end
    return converted.powers
end

function solve_module(source, out, spacing_m)
    if ispath(out)
        error("새 출력 폴더를 지정하세요.")
    end
    mkpath(out)
    target = joinpath(out, "case.toml")
    power = prepare_input(source, target, spacing_m)
    params = TOML.parsefile(target)
    println("CASE ", spacing_m, " ", power)
    flush(stdout)
    elapsed = @elapsed result = NuriHeat3D.run_heat_assembly_case(params)
    solution = result.steady
    operator = solution.operator
    stiffness = operator.stiffness
    rhs = assemble_load(operator, 0.0)
    temperature = solution.free_temperature_K
    imbalance = norm(stiffness * temperature - rhs) / norm(rhs)
    heat, internal = boundary_heat(solution)
    interface_W = link_heat(solution)
    println("SOLVE ", spacing_m, " ", size(stiffness), " ", nnz(stiffness), " ", elapsed, " ", heat, " ", internal,
        " ", result.probe_values_K, " ", extrema(result.temperature_K), " ", imbalance, " ", interface_W)
    flush(stdout)
    write_system(out, stiffness, rhs)
    write(joinpath(out, "temperature.bin"), temperature)
    links = Dict{String, Any}[]
    for (index, link) in enumerate(operator.links)
        push!(links, Dict("from" => result.problem.names[link.a], "to" => result.problem.names[link.b],
            "area_m2" => link.area_m2, "heat_W" => interface_W[index]))
    end
    cells = Dict{String, Any}[]
    open(joinpath(out, "field.csv"), "w") do stream
        println(stream, "part,x_m,y_m,z_m,temperature_K")
        for (number, part) in enumerate(params["part"])
            name = part["name"]
            box = only(part["geometry"]["shapes"])
            size_m = box["size"]
            position = box["center"] .- size_m ./ 2
            nodes = NuriHeat3D.part_nodes(result.space, number)
            part_space = result.space.parts[number]
            part_values = view(result.temperature_K, nodes)
            lowest, highest = extrema(part_values)
            push!(cells, Dict("id" => name, "min_K" => lowest, "max_K" => highest, "center_m" => box["center"],
                "size_m" => size_m, "power_W" => get(power, name, 0.0)))
            for k in 0:12, row in 0:8, column in 0:8
                point = Tuple(position .+ size_m .* [column / 8, row / 8, k / 12])
                value = NuriHeat3D.surface_temperature(part_space, part_values, point)
                if value === nothing
                    error("온도 표본이 도형 밖에 있습니다. $(name) $(point)")
                end
                println(stream, join((name, point..., value), ","))
            end
        end
    end
    summary = Dict("cell" => cells, "links" => links, "input_W" => sum(values(power)), "generated_W" => internal,
        "boundary_W" => heat, "nodes" => length(rhs), "nonzeros" => nnz(stiffness), "spacing_m" => spacing_m,
        "residual" => imbalance, "elapsed_s" => elapsed, "centers_K" => result.probe_values_K)
    open(joinpath(out, "summary.toml"), "w") do output
        TOML.print(output, summary; sorted=true)
    end
    return nothing
end

if length(ARGS) < 3
    error("run_module.jl 입력.toml 새결과폴더 격자간격_m [다음_격자간격_m …]")
end
for step in ARGS[3:end]
    solve_module(ARGS[1], joinpath(ARGS[2], "h" * step), parse(Float64, step))
end
