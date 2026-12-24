# 케이스를 풀고 정답 CSV와 견준다.

struct Reference
    names::Vector{String}
    times::Vector{Float64}
    values::Matrix{Float64}
end

function read_reference(path)
    text = chopprefix(read(path, String), "\ufeff")
    data, header = readdlm(IOBuffer(text), ',', Float64, '\n'; header=true, quotes=true)
    return Reference(String.(vec(header))[2:end], data[:, 1], data[:, 2:end])
end

struct ColumnError
    name::String
    maximum::Float64    # 가장 큰 차이 (그 열의 단위)
    scale::Float64      # 나눈 크기: 그 열의 변화 폭, 너무 작으면 같은 단위 열의 가장 큰 폭의 1e-6배
end

relative(error::ColumnError) = error.maximum / error.scale

last_unit(name) = String(last(split(name, '|')))

function column_scales(reference)
    spans = Dict{String, Float64}()
    ranges = [maximum(column) - minimum(column) for column in eachcol(reference.values)]
    sizes = [maximum(abs, column) for column in eachcol(reference.values)]
    for (name, range) in zip(reference.names, ranges)
        spans[last_unit(name)] = max(get(spans, last_unit(name), 0.0), range)
    end
    # 변하지 않는 열은 크기로 나눈다.
    return [max(range, 1e-6 * spans[last_unit(name)], range > 1e-9 * size ? 0.0 : size, 1e-12)
        for (name, range, size) in zip(reference.names, ranges, sizes)]
end

function compare_columns(reference, result, probes)
    scales = column_scales(reference)
    errors = ColumnError[]
    for (index, name) in enumerate(reference.names)
        if !haskey(probes, name)
            continue
        end
        source = only(probes[name])
        colon = findlast(':', source)
        block, port = source[1:prevind(source, colon)], parse(Int, source[colon+1:end])
        values = result.outputs[block][port, :]
        push!(errors, ColumnError(name, maximum(abs, values .- reference.values[:, index]), scales[index]))
    end
    return sort!(errors; by=relative, rev=true)
end

"""
    run_example(folder; relative_tolerance=1e-8, absolute_tolerance=1e-8) -> NamedTuple

예제 폴더 하나를 옮기고 풀어 견준다. `errors`는 상대 차이가 큰 차례의 열이다.
"""
function run_example(folder; relative_tolerance=1e-8, absolute_tolerance=1e-8, case_path=nothing)
    netlist = read_netlist(folder)
    reference = read_reference(joinpath(folder, "$(netlist.model).ref.csv"))
    builder = build_case(netlist, reference.names)
    maximum_step = something(tryparse(Float64, netlist.settings["MaxStep"]), Inf)
    case = case_dictionary(builder; t_end=reference.times[end], n_steps=length(reference.times) - 1,
        relative_tolerance, absolute_tolerance, maximum_step)
    path = something(case_path, tempname() * ".toml")
    open(io -> TOML.print(io, case), path, "w")
    started = time()
    result = NuriCore.run_case(NuriCore.load_case(path))
    seconds = time() - started
    return (; model=netlist.model, warnings=builder.warnings, errors=compare_columns(reference, result, builder.probes),
        columns=length(reference.names), seconds, result)
end
